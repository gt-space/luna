use std::{
    io::ErrorKind,
    net::{SocketAddr, UdpSocket},
    time::{Instant, SystemTime, UNIX_EPOCH},
};

use common::comm::{
    gpio::{GpioPin, PinMode, RpiPin},
    sslep::{SslepChannelType, SslepControlMessage, SslepDataPoint, SslepSensorDataPoint},
    ADCFamily, ADCKind, SSLEPADC,
};

// Verify this is the crate with the correct
// 24-bit ADS124S06 implementation.
use ads124s06::ADC;
use linux_embedded_hal::I2cdev;

use crate::{
    adc::{init_adcs, poll_adcs, reset_adcs, start_adcs},
    command::{execute, init_gpio, safe_shutdown, CommandOutcome},
    communication::{check_heartbeat, establish_flight_computer_connection, send_data},
    max6675::{Error as Max6675Error, Max6675},
    pins::{SpiDevice, GPIO_CONTROLLER, SPI_INFO},
    tmp112::Tmp112,
};

// Linux I2C bus for TMP112 board temperature sensors.
const I2C_BUS_PATH: &str = "/dev/i2c-1";

// Default SPI device node on SPI0 for MAX6675 thermocouples using manual GPIO CS pins.
const DEFAULT_TC_SPI_DEV: &str = "/dev/spidev0.0";

// TMP112 I2C addresses (U8–U11), set by ADD0 pin wiring:
// U8: ADD0=GND  → 0x48
// U9: ADD0=V+   → 0x49
// U10: ADD0=SDA → 0x4A
// U11: ADD0=SCL → 0x4B
const TMP112_ADDRESSES: [u8; 4] = [0x48, 0x49, 0x4A, 0x4B];

type ThermocoupleSensor = Max6675<RpiPin<'static>>;

// Four possible SSLEP states.
pub enum State {
    Init,
    Connect(ConnectData),
    MainLoop(MainLoopData),
    Abort(AbortData),
}

#[derive(Clone, Copy)]
pub struct AbortInfo {
    pub received_abort: bool,
    pub last_heard_from_fc: Instant,
    pub time_aborted: Option<Instant>,
}

pub struct ConnectData {
    pub adcs: Vec<Box<dyn ADCFamily>>,
    pub i2c: I2cdev,
    pub tmp112s: Vec<Tmp112>,
    pub thermocouples: Vec<ThermocoupleSensor>,
    pub abort_info: AbortInfo,
}

pub struct MainLoopData {
    adcs: Vec<Box<dyn ADCFamily>>,
    i2c: I2cdev,
    tmp112s: Vec<Tmp112>,
    thermocouples: Vec<ThermocoupleSensor>,
    my_data_socket: UdpSocket,
    my_command_socket: UdpSocket,
    fc_address: SocketAddr,
    hostname: String,
    last_heard_from_fc: Instant,
}

pub struct AbortData {
    adcs: Vec<Box<dyn ADCFamily>>,
    pub abort_info: AbortInfo,
}

// Handle transitions between SSLEP states.
impl State {
    pub fn next(self) -> Self {
        match self {
            State::Init => init(),

            State::Connect(data) => connect(data),

            State::MainLoop(data) => main_loop(data),

            State::Abort(data) => abort(data),
        }
    }
}

// Initialize SSLEP hardware.
fn init() -> State {
    // Request inactive GPIO outputs.
    init_gpio().expect("SSLEP GPIO initialization failed");

    let mut adcs: Vec<Box<dyn ADCFamily>> = Vec::with_capacity(2);

    // SSLEP contains two ADS124S06 ADC chips.
    // Keep this order consistent with adc.rs.
    let devices = [
        (SpiDevice::PowerAdc, ADCKind::Sslep(SSLEPADC::Power)),
        (
            SpiDevice::CurrentLoopAdc,
            ADCKind::Sslep(SSLEPADC::CurrentLoopPt),
        ),
    ];

    for (device, kind) in devices {
        let info = SPI_INFO
            .get(&device)
            .expect("Missing ADC SPI configuration");

        let bus = info.spi_device.expect("Missing SPI device path");

        let drdy = info.drdy.expect("Missing ADC DRDY pin mapping");

        // Create Raspberry Pi DRDY GPIO input.
        let mut drdy_pin = GPIO_CONTROLLER.get_pin(drdy.pin_num);

        drdy_pin.mode(PinMode::Input);

        let boxed_drdy: Box<dyn GpioPin> = Box::new(drdy_pin);

        // Create an ADC using the existing driver.
        // Linux SPI manages CE0/CE1 chip selects.
        let adc = ADC::new_with_gpio_pins(bus, Some(boxed_drdy), None, kind)
            .expect("Failed to construct SSLEP ADC");

        adcs.push(Box::new(adc));
    }

    // Configure ADC registers.
    init_adcs(&mut adcs);

    // Open the I2C bus for TMP112 board temperature sensors.
    let i2c = I2cdev::new(I2C_BUS_PATH).expect("Failed to open I2C bus for TMP112 sensors");

    // Construct one Tmp112 handle per sensor (U8–U11).
    let tmp112s: Vec<Tmp112> = TMP112_ADDRESSES
        .iter()
        .map(|&addr| Tmp112::new(addr).expect("Invalid TMP112 I2C address"))
        .collect();

    // Construct MAX6675 thermocouple handles for Thermocouple0–Thermocouple2.
    let tc_devices = [
        SpiDevice::Thermocouple0,
        SpiDevice::Thermocouple1,
        SpiDevice::Thermocouple2,
    ];

    let mut thermocouples: Vec<ThermocoupleSensor> = Vec::with_capacity(tc_devices.len());

    for device in tc_devices {
        let info = SPI_INFO
            .get(&device)
            .expect("Missing thermocouple SPI configuration");

        let cs_pin = GPIO_CONTROLLER.get_pin(info.cs.pin_num);
        let spi_path = info.spi_device.unwrap_or(DEFAULT_TC_SPI_DEV);

        let tc = Max6675::open(spi_path, cs_pin)
            .unwrap_or_else(|err| panic!("Failed to open MAX6675 on {spi_path}: {err}"));

        thermocouples.push(tc);
    }

    State::Connect(ConnectData {
        adcs,
        i2c,
        tmp112s,
        thermocouples,
        abort_info: AbortInfo {
            received_abort: false,
            last_heard_from_fc: Instant::now(),
            time_aborted: None,
        },
    })
}

// Establish connection with the Flight Computer.
fn connect(mut data: ConnectData) -> State {
    // communication.rs must match this signature.
    let (data_socket, command_socket, fc_address, hostname, abort_info) =
        establish_flight_computer_connection(&mut data);

    data_socket
        .set_nonblocking(true)
        .expect("Failed to configure data socket");

    command_socket
        .set_nonblocking(true)
        .expect("Failed to configure command socket");

    // Start continuous ADC conversions.
    start_adcs(&mut data.adcs);

    State::MainLoop(MainLoopData {
        adcs: data.adcs,
        i2c: data.i2c,
        tmp112s: data.tmp112s,
        thermocouples: data.thermocouples,
        my_data_socket: data_socket,
        my_command_socket: command_socket,
        fc_address,
        hostname,
        last_heard_from_fc: abort_info.last_heard_from_fc,
    })
}

// Receive and execute up to 10 commands.
// Returns true if SSLEP must abort.
fn process_commands(command_socket: &UdpSocket, fc_address: &SocketAddr) -> bool {
    let mut buffer = [0u8; 1024];

    for _ in 0..10 {
        let (size, sender) = match command_socket.recv_from(&mut buffer) {
            Ok(packet) => packet,

            Err(err) if err.kind() == ErrorKind::WouldBlock => {
                break;
            }

            Err(err) => {
                eprintln!("SSLEP command socket error: {err}");
                return true;
            }
        };

        // Preliminary sender check only.
        // IP matching is not authentication.
        if sender.ip() != fc_address.ip() {
            eprintln!("Unexpected SSLEP command sender: {sender}");
            continue;
        }

        // Deserialize the received command.
        let command = match postcard::from_bytes::<SslepControlMessage>(&buffer[..size]) {
            Ok(command) => command,

            Err(err) => {
                eprintln!("Invalid SSLEP command: {err}");
                continue;
            }
        };

        // Execute the command directly.
        match execute(command) {
            Ok(CommandOutcome::Continue) => {}

            Ok(CommandOutcome::AbortRequested) => {
                return true;
            }

            Err(err) => {
                eprintln!("SSLEP command failed: {err:?}");
                return true;
            }
        }
    }

    false
}

// Read all four TMP112 board temperature sensors over I2C.
// Returns one SslepDataPoint per sensor that responds.
fn poll_tmp112s(i2c: &mut I2cdev, tmp112s: &[Tmp112]) -> Vec<SslepDataPoint> {
    let mut datapoints = Vec::with_capacity(tmp112s.len());

    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64();

    for (index, sensor) in tmp112s.iter().enumerate() {
        match sensor.read_temperature_celsius(i2c) {
            Ok(celsius) => {
                datapoints.push(SslepDataPoint::Sensor(SslepSensorDataPoint {
                    // 1-indexed channel number, matching ADC convention.
                    channel: (index + 1) as u32,
                    channel_type: SslepChannelType::BoardTemperature,
                    // Convert Celsius → Kelvin for flight2 ingestion.
                    value: f64::from(celsius) + 273.15,
                    timestamp,
                }));
            }

            Err(err) => {
                eprintln!("TMP112 at 0x{:02X} read failed: {err:?}", sensor.address());
            }
        }
    }

    datapoints
}

// Read all MAX6675 thermocouple sensors over SPI.
// Returns one SslepDataPoint per sensor that responds.
fn poll_thermocouples(thermocouples: &mut [ThermocoupleSensor]) -> Vec<SslepDataPoint> {
    let mut datapoints = Vec::with_capacity(thermocouples.len());

    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64();

    for (index, tc) in thermocouples.iter_mut().enumerate() {
        match tc.get_temperature() {
            Ok(celsius) => {
                datapoints.push(SslepDataPoint::Sensor(SslepSensorDataPoint {
                    channel: (index + 1) as u32,
                    channel_type: SslepChannelType::Thermocouple,
                    // Convert Celsius → Kelvin for flight ingestion.
                    value: f64::from(celsius) + 273.15,
                    timestamp,
                }));
            }
            Err(Max6675Error::ThermocoupleDisconnected) => {
                eprintln!(
                    "MAX6675 channel {} thermocouple disconnected",
                    index + 1
                );
            }
            Err(Max6675Error::BusError) => {
                eprintln!("MAX6675 channel {} SPI/bus error", index + 1);
            }
        }
    }

    datapoints
}

// Main operation loop.
fn main_loop(mut data: MainLoopData) -> State {
    // Check whether the Flight Computer is alive.
    // The heartbeat function must validate its sender.
    let (updated_time, should_abort) = check_heartbeat(
        &data.my_data_socket,
        &data.my_command_socket,
        data.last_heard_from_fc,
    );

    data.last_heard_from_fc = updated_time;

    // Abort if heartbeat timeout occurs.
    if should_abort {
        return enter_abort(data);
    }

    // Process commands received from FC.
    if process_commands(&data.my_command_socket, &data.fc_address) {
        return enter_abort(data);
    }

    // Read Power ADC and Current Loop ADC.
    let mut datapoints = poll_adcs(&mut data.adcs);

    // Read board temperature sensors and append to datapoints.
    let tmp_readings = poll_tmp112s(&mut data.i2c, &data.tmp112s);
    datapoints.extend(tmp_readings);

    // Read thermocouple sensors and append to datapoints.
    let tc_readings = poll_thermocouples(&mut data.thermocouples);
    datapoints.extend(tc_readings);

    // Send all measurements to Flight Computer.
    send_data(
        &data.my_data_socket,
        &data.fc_address,
        data.hostname.clone(),
        datapoints,
    );

    State::MainLoop(data)
}

// Enter the abort state.
fn enter_abort(mut data: MainLoopData) -> State {
    // Request the assumed inactive GPIO levels.
    if let Err(err) = safe_shutdown() {
        eprintln!("CRITICAL: SSLEP shutdown failed: {err:?}");
    }

    // Stop ADC conversions.
    reset_adcs(&mut data.adcs);

    State::Abort(AbortData {
        adcs: data.adcs,
        abort_info: AbortInfo {
            received_abort: true,
            last_heard_from_fc: data.last_heard_from_fc,
            time_aborted: Some(Instant::now()),
        },
    })
}

// Remain in abort until an explicitly verified
// recovery procedure is implemented.
fn abort(data: AbortData) -> State {
    State::Abort(data)
}