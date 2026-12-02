mod cli;
mod common_so;
mod config_readout;
// Only the `Controller` trait is shared; the rest is used through guidance.
#[allow(dead_code)]
mod control;
// The CSV trajectory loaders and `INVALID_COMMAND` are for tests and the
// benches; the flight logic loads gain folders and calls `try_step`.
#[allow(dead_code)]
mod ctv_controller;
#[cfg(test)]
mod ctv_controller_dev_tests;
mod ctv_allocation;
mod device;
mod ec_bench;
mod ec_link;
mod file_logger;
// Only the sim-plant bench checks gain folders so far.
#[cfg_attr(not(feature = "sim-plant"), allow(dead_code))]
mod gain_manifest;
// The flight logic and the frame it flies in. Wired into the main loop by
// `gnc_loop`; the SIL bench drives it directly.
#[allow(dead_code)]
mod gnc;
mod gps;
mod guidance;
mod imu_logger;
mod lidar;
#[allow(dead_code)]
mod nav_frame;
// Only the GMEKF is used so far, by shadow_nav.
#[allow(dead_code)]
mod navigate;
mod sensors;
mod sequence;
// Scoring and the nav stand-in for the SIL bench.
#[allow(dead_code)]
mod sil;
#[cfg(feature = "sim-plant")]
mod sil_bridge;
#[cfg(feature = "sil")]
mod sil_feed;
#[cfg(feature = "sil")]
mod sil_sensors;
mod servo;
// The vehicle config with the measured allocation: read by the flight logic;
// the SIL bench also uses its caps and thrusts.
#[allow(dead_code)]
mod bench_config;
mod shadow_nav;
#[cfg(feature = "sim-plant")]
mod sim_plant;
mod state;
// Not called from the main loop yet.
#[allow(dead_code)]
mod tvc;
// Only the angle -> extension conversion is used so far.
#[allow(dead_code)]
mod tvc_actuator;

use std::{
    collections::HashMap,
    env,
    ffi::OsStr,
    net::{SocketAddr, TcpStream, UdpSocket},
    os::unix::net::UnixDatagram,
    process::Command,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

use common::{
    comm::{
        bms,
        ec_link::{EcState, EC_ADDRESS, EC_PORT, FC_PORT},
        AbortStage, FlightControlMessage, Sequence, VehicleState,
    },
    sequence::{command_socket_path, vehicle_state_path},
};
use mmap_sync::{locks::LockDisabled, synchronizer::Synchronizer};
use wyhash::WyHash;

use crate::{
    cli::{parse as parse_cli, RuntimeConfig, WorkerConfig},
    common_so::{materialize_common_so, python_path_for},
    device::{AbortStages, Devices, Mappings},
    ec_link::{EcLinkHandle, LinkConfig},
    file_logger::{FileLogger, TimestampedVehicleState},
    gps::GpsHandle,
    sensors::{spawn_imu_adc_worker, ImuAdcSample, MagBarSample, SensorHandle},
    sequence::Sequences,
    servo::ServoError,
    state::Ingestible,
};

const SERVO_SOCKET_ADDRESSES: [(&str, u16); 5] = [
    ("192.168.1.10", 5025),
    ("gui-08.local", 5025),
    ("server-01.local", 5025),
    ("server-02.local", 5025),
    ("localhost", 5025),
];
const FC_SOCKET_ADDRESS: (&str, u16) = ("0.0.0.0", 4573);
const DEVICE_COMMAND_PORT: u16 = 8378;
const SERVO_DATA_PORT: u16 = 7201;

/// Total MTU enforced by the TEL radio link, counting the IP packet as a
/// whole. Radio telemetry must fit within this bound because the TEL path does
/// not fragment frames for us.
const RADIO_MTU: usize = 255;

/// IPv4 plus UDP header overhead for radio telemetry packets. This leaves the
/// remainder of the TEL MTU available for the compressed `VehicleState`
/// payload.
const RADIO_IPV4_UDP_OVERHEAD: usize = 20 + 8;

/// Maximum compressed radio telemetry payload that can be serialized into one
/// TEL UDP datagram without exceeding the radio MTU.
const RADIO_PAYLOAD_MTU: usize = RADIO_MTU - RADIO_IPV4_UDP_OVERHEAD;

/// How quickly a sequence must read from the shared VehicleState before the
/// data becomes corrupted.
const MMAP_GRACE_PERIOD: Duration = Duration::from_millis(20);

/// How long from the last received message before a board is considered
/// disconnected.
const TIME_TO_LIVE: Duration = Duration::from_millis(350);

/// How many times a reconnect will be tried with a disconnected servo.
const SERVO_RECONNECT_RETRY_COUNT: u8 = 1;

/// The TCP timeout for re-establishing connection with a disconnected servo.
const SERVO_RECONNECT_TIMEOUT: Duration = Duration::from_millis(50);

/// How often the refresh rate data decays over time.
const DECAY: f64 = 0.9;

/// How often we want to update servo
const FC_TO_SERVO_RATE: Duration = Duration::from_millis(10);

/// How often we want to send compressed radio telemetry over TEL.
const FC_TO_SERVO_RADIO_RATE: Duration = Duration::from_millis(100);

// How often we want to log
const LOG_INTERVAL: Duration = Duration::from_millis(5);

/// How often we want to send hearbeats
const SEND_HEARTBEAT_RATE: Duration = Duration::from_millis(50);

/// If we do not hear from servo for this amount of time, we abort
const SERVO_TO_FC_TIME_TO_LIVE: Duration = Duration::from_secs(1); // 1 second buffer

const GOLDFISH_SYSTEM_SAFE_TIMER: Duration = Duration::from_secs(60 * 25); // 25 minutes

/// If the umbilical bus voltage drops below this threshold and we have observed
/// valid umbilical bus voltage samples, we start the goldfish system safe
/// timer. Ground computer configuration should not be affected.
const UMBILICAL_BUS_VOLTAGE_THRESHOLD: f64 = 10.0; // 10 V

/// Handles for the runtime workers.
struct WorkerHandles {
    gps_handle: Option<GpsHandle>,
    mag_bar_handle: Option<SensorHandle<MagBarSample>>,
    imu_adc_handle: Option<SensorHandle<ImuAdcSample>>,
}

impl WorkerHandles {
    fn gps(&self) -> Option<&GpsHandle> {
        self.gps_handle.as_ref()
    }

    fn mag_bar(&self) -> Option<&SensorHandle<MagBarSample>> {
        self.mag_bar_handle.as_ref()
    }

    fn imu_adc(&self) -> Option<&SensorHandle<ImuAdcSample>> {
        self.imu_adc_handle.as_ref()
    }
}

fn main() -> ! {
    // Parse the runtime configuration from the command line arguments
    let runtime_config: RuntimeConfig = parse_cli();

    if let Some(sections) = &runtime_config.show_config {
        config_readout::print(sections, &runtime_config);
        std::process::exit(0);
    }

    // EC bench modes: only the EC link runs
    if runtime_config.ec_check {
        ec_bench::check(start_ec_link());
    }
    if runtime_config.ec_bench {
        ec_bench::run(start_ec_link());
    }

    // The vehicle of the multi-process SIL run: the plant and its sensors
    #[cfg(feature = "sim-plant")]
    if let Some(config) = runtime_config.sil_bridge.clone() {
        sil_bridge::run(config);
    }

    // Bench test: fly the precompiled plant and drive the EC; nothing else
    // (servo, sensors, sequences) runs
    #[cfg(feature = "sim-plant")]
    if let Some(config) = runtime_config.sim_plant.clone() {
        sim_plant::run(config, start_ec_link());
    }

    // Materialize the built libcommon.so file to a temporary directory on disk
    let common_so_dir = materialize_common_so().expect("Unable to materialize common.so");
    let common_python_path =
        python_path_for(common_so_dir).expect("Unable to build PYTHONPATH for common.so");

    // Checks if all the python dependencies are in order.
    if let Err(missing) =
        check_python_dependencies(&["common"], Some(common_python_path.as_os_str()))
    {
        let mut error_message = "The following packages are missing:".to_string();

        for dependency in missing {
            error_message.push_str("\n\t");
            error_message.push_str(&dependency);
        }

        panic!("{}", error_message);
    }

    // Initialize file logger
    let file_logger_config = runtime_config.logger_config.clone();
    let file_logger = match FileLogger::new(file_logger_config.clone()) {
        Ok(logger) => {
            if file_logger_config.enabled {
                println!(
                    "File logging enabled. Log directories: {:?}",
                    file_logger_config.log_dirs
                );
            }
            Some(logger)
        }
        Err(e) => {
            eprintln!(
                "Warning: Failed to initialize file logger: {}. Continuing without file logging.",
                e
            );
            None
        }
    };

    let socket: UdpSocket = UdpSocket::bind(FC_SOCKET_ADDRESS).unwrap_or_else(|_| {
        panic!(
            "Couldn't open port {} on IP address {}",
            FC_SOCKET_ADDRESS.1, FC_SOCKET_ADDRESS.0
        )
    });
    socket
        .set_nonblocking(true)
        .expect("Cannot set incoming to non-blocking.");
    let radio_socket =
        servo::make_radio_socket().expect("Cannot create TEL radio telemetry socket.");
    let command_path = command_socket_path();
    if let Err(error) = std::fs::remove_file(&command_path) {
        if error.kind() != std::io::ErrorKind::NotFound {
            panic!("Could not clear sequence socket {}: {error}", command_path.display());
        }
    }
    let command_socket: UnixDatagram = UnixDatagram::bind(&command_path).unwrap_or_else(|error| {
        panic!("Could not open sequence command socket {}: {error}", command_path.display())
    });
    command_socket
        .set_nonblocking(true)
        .expect("Cannot set sequence command socket to non-blocking.");
    let ec_link = start_ec_link();

    // TODO: HAVE THIS IN A STRUCT CALLED MAIN LOOP DATA
    let mut mappings: Mappings = Vec::new();
    let mut devices: Devices = Devices::new();
    let mut sequences: Sequences = HashMap::new();
    let mut synchronizer: Synchronizer<WyHash, LockDisabled, 1024, 500_000> =
        Synchronizer::with_params(vehicle_state_path().as_os_str());
    let mut abort_stages: AbortStages = Vec::new();

    // Create channel for sending vehicle state to GPS worker for logging (bounded
    // for try_send)
    let (vehicle_state_sender, vehicle_state_receiver) = mpsc::sync_channel(100);

    // Clone file logger sender for GPS worker thread
    let file_logger_sender = file_logger.as_ref().map(|logger| logger.clone_sender());

    // Start the runtime workers based on the runtime configuration
    let worker_handles: WorkerHandles = start_runtime_workers(
        runtime_config.worker_config,
        vehicle_state_receiver,
        file_logger_sender,
        runtime_config.print_gps,
    );
    let mut lidars = runtime_config
        .worker_config
        .lidar_enabled()
        .then(lidar::Lidar::start_pair);
    let mut last_lidar_sent: [Option<(u32, Instant)>; 4] = [None; 4];

    // Simulated sensors (SIL builds only)
    #[cfg(feature = "sil")]
    let sil_feed = runtime_config.sil_feed.map(|port| {
        let feed = sil_feed::SilFeed::bind(port).unwrap_or_else(|e| {
            eprintln!("--sil-feed: cannot listen on UDP {port}: {e}");
            std::process::exit(1);
        });

        println!("SIL: simulated sensors arrive on UDP {port}.");

        feed
    });
    // Where the bridge's clock starts on ours: set by its first sample
    #[cfg(feature = "sil")]
    let mut sil_epoch: Option<Instant> = None;
    // SIL: where the RCS fan duties go, for a plant that has roll torque
    #[cfg(feature = "sil")]
    let sil_roll = runtime_config.sil_roll_to.map(|to| {
        let socket = std::net::UdpSocket::bind(("0.0.0.0", 0))
            .and_then(|socket| socket.connect(to).map(|()| socket))
            .unwrap_or_else(|e| {
                eprintln!("--sil-roll-to: cannot send to {to}: {e}");
                std::process::exit(1);
            });

        println!("SIL: the RCS fan duties go to {to}.");

        socket
    });
    // The plant's true state, the newest the bridge sent
    #[cfg(feature = "sil")]
    let mut sil_truth: Option<(Instant, [f64; 13])> = None;
    // SIL: how far the estimate is from the truth, summed over a second
    #[cfg(feature = "sil")]
    let mut sil_error = sil::EstimateError::default();
    // SIL: how long the EC takes to act on the demands
    #[cfg(feature = "sil")]
    let mut sil_apply_lag = sil::ApplyLag::default();
    #[cfg(feature = "sil")]
    let mut sil_rate_history: std::collections::VecDeque<nalgebra::Vector3<f64>> =
        std::collections::VecDeque::new();

    // The GMEKF. Without --gnc-gains it runs in shadow mode: logged only,
    // never feeds control.
    let mut shadow_nav = start_shadow_nav(&runtime_config);

    // The flight logic, if asked for. A start the operator asked for that
    // cannot be honored stops the FC here, instead of flying without it.
    let mut guidance = match &runtime_config.guidance {
        Some(config) => match guidance::Guidance::new(config, Instant::now()) {
            Ok(guidance) if shadow_nav.is_some() => Some(guidance),
            Ok(_) => {
                eprintln!("Guidance: the navigation filter did not start, and it flies on it.");
                std::process::exit(1);
            }
            Err(e) => {
                eprintln!("Guidance: {e}");
                std::process::exit(1);
            }
        },
        None => None,
    };

    // Print config readout prior to startup
    config_readout::print(&[], &runtime_config);
    println!(
        "Flight Computer running on version {}\n",
        env!("CARGO_PKG_VERSION")
    );
    println!("!!!! ATTENTION !!! ATTENTION !!!!");
    println!(" THIS VERSION IS HIGHLY UNSTABLE ");
    println!("!!!! ATTENTION !!! ATTENTION !!!!");
    println!("DO NOT USE FOR ANYTHING DANGEROUS");
    println!("!!!! ATTENTION !!! ATTENTION !!!!");
    thread::sleep(Duration::from_secs(5));
    println!("\nStarting...\n");

    // Enable optional performance debug logging for the main loop.
    let fc_perf_debug = env::var("FC_PERF_DEBUG").is_ok();
    if fc_perf_debug {
        eprintln!("FC_PERF_DEBUG enabled");
    }

    let (mut servo_stream, mut servo_address, mut last_received_from_servo) = loop {
        match servo::establish(&servo_addresses(), None, 3, Duration::from_secs(2)) {
            Ok((stream, address)) => {
                println!("Connected to servo successfully. Beginning control cycle...\n");
                break (stream, address, Instant::now());
            }
            Err(e) => {
                println!("Couldn't connect due to error: {e}\n");
                thread::sleep(Duration::from_secs(2));
            }
        }
    };

    // What has arrived of the message servo is sending: reading it never waits
    let mut servo_frames = servo::FrameReader::new();

    // TODO: put this information into a struct, maybe call it main_loop_info or
    // something?
    let mut last_sent_to_servo = Instant::now(); // for sending messages to servo
    let mut last_sent_radio_to_servo = Instant::now();
    let mut radio_encoder = servo::RadioTelemetryEncoder::default();
    let mut radio_buffer = [0u8; RADIO_PAYLOAD_MTU];
    let mut last_heartbeat_sent = Instant::now(); // for sending messages to boards
    let mut aborted = false;
    let mut last_sent_to_gps_worker = Instant::now();
    // When the CTV status was last published to the operator
    // The flight logic was flying at the last step, and when to level the filter again
    let mut was_flying = false;
    let mut relevel_nav_at: Option<Instant> = None;
    let mut last_ctv_status = Instant::now();
    // The latest control periods, for the operator's plots. Servo keeps the newest
    // frame and forwards it ten times a second, so the status carries a sliding
    // window, longer than that interval, and the plots drop what they have seen.
    let mut ctv_samples: Vec<common::comm::ctv::CtvSample> = Vec::new();
    // The control schedule starts now, not when the process did
    if let Some(guidance) = guidance.as_mut() {
        guidance.restart_clock(Instant::now());
    }
    // Tracks when umbilical bus voltage first drops to 0 V.
    let mut umbilical_drop_start: Option<Instant> = None;
    // Tracks whether we've already disabled SAM power for the current umbilical
    // drop event.
    let mut sam_power_disabled_for_goldfish = false;
    // Tracks whether we've ever observed a valid umbilical bus voltage sample on
    // this run. This prevents the Goldfish timer from running in configurations
    // where the umbilical bus is not physically connected (ie. ground computer)
    let mut seen_valid_umbilical_voltage = false;
    loop {
        let loop_start = Instant::now();

        // Pull any new message from servo if we are still communicating with it.
        let servo_message = if devices.servo_communication_enabled() {
            get_servo_data(
                &mut servo_stream,
                &mut servo_frames,
                &mut servo_address,
                &mut last_received_from_servo,
                &mut aborted,
                &mut devices,
            )
        } else {
            None
        };

        if !aborted
            && devices.servo_disconnect_abort_enabled()
            && (Instant::now().duration_since(last_received_from_servo) > SERVO_TO_FC_TIME_TO_LIVE)
        {
            println!(
        "FC to Servo timer of {} has expired while servo disconnect monitoring is enabled. Sending abort messages to boards.",
        SERVO_TO_FC_TIME_TO_LIVE.as_secs_f64()
      );
            aborted = true;
            // On servo loss-of-communication while on the ground, we immediately
            // abort after SERVO_TO_FC_TIME_TO_LIVE seconds.
            devices.send_sams_abort(&socket, &mut sequences);
            abort_ctv(ec_link.as_ref(), guidance.as_mut());
        }

        // decoding servo message, if it was received
        if let Some(command) = servo_message {
            println!("Recieved a FlightControlMessage: {command:#?}");

            match command {
                FlightControlMessage::Abort => {
                    devices.send_sams_abort(&socket, &mut sequences);
                    abort_ctv(ec_link.as_ref(), guidance.as_mut());
                }
                FlightControlMessage::AbortStageConfig(config) => {
                    devices.create_abort_stage(&mappings, &mut abort_stages, config)
                }
                FlightControlMessage::SetAbortStage(stage_name) => {
                    devices.handle_setting_abort_stage(&socket, stage_name, &mut abort_stages)
                }
                FlightControlMessage::BmsCommand(c) => devices.send_bms_command(&socket, c),
                FlightControlMessage::RecoCommand(reco_command) => {
                    devices.handle_gui_reco_command(worker_handles.gps(), reco_command);
                }
                FlightControlMessage::CtvCommand(command) => {
                    handle_ctv_command(
                        command,
                        ec_link.as_ref(),
                        guidance.as_mut(),
                        shadow_nav.as_mut(),
                    );
                }
                FlightControlMessage::Trigger(_) => {
                    // Triggers are not implemented. This used to be a todo!(),
                    // which let a message from the network panic the FC.
                    eprintln!("Received a Trigger, which the FC does not support; ignored.");
                }
                FlightControlMessage::Mappings(m) => {
                    // duplicate mappings don't require abort stage to be reset
                    if m != mappings {
                        mappings = m;
                        devices.sync_configured_valves(&mappings);

                        // send clear message to sams. this is needed as with new mappings
                        // we restart the abort stage sequence and are in the
                        // default stage again.
                        devices.send_sam_clear_abort_stage(&socket);

                        // restart the abort stage sequence
                        start_abort_stage_process(
                            &mut abort_stages,
                            &mappings,
                            &mut sequences,
                            &mut devices,
                        );
                    } else {
                        println!("Same mappings re-submitted!");
                    }
                }
                FlightControlMessage::Sequence(ref s) => {
                    sequence::execute(&mappings, s, &mut sequences)
                }
                FlightControlMessage::StopSequence(n) => {
                    if let Err(e) = sequence::kill(&mut sequences, &n) {
                        eprintln!("There was an issue in stopping sequence '{n}': {e}");
                    }
                }
                FlightControlMessage::CameraEnable(should_enable) => {
                    devices.send_sams_toggle_camera(&socket, should_enable)
                }
                FlightControlMessage::ClearAbortStatus => {
                    devices.send_sams_clear_abort_status(&socket);
                }
                _ => {
                    eprintln!("Received a FlightControlMessage that is not supported: {command:#?}")
                }
            };
        }

        // updates records
        devices.update_last_updates();

        // Ingest any newly available GPS and RECO samples without blocking the
        // control loop.
        if let Some(handle) = worker_handles.gps() {
            if let Some(gps_reco_sample) = handle.try_get_sample() {
                if let Some(gps) = gps_reco_sample.gps {
                    if let Some(nav) = shadow_nav.as_mut() {
                        nav.gps(Instant::now(), &gps);
                    }
                    devices.update_gps(gps);
                }
                // Update all three RECO MCU states
                devices.update_reco(gps_reco_sample.reco);
            }
        }

        // Ingest any newly available IMU/ADC samples from the worker
        if let Some(handle) = worker_handles.imu_adc() {
            while let Ok(sample) = handle.try_read() {
                if let (Some(nav), Some(imu)) = (shadow_nav.as_mut(), sample.imu) {
                    nav.imu(sample.imu_read_at, imu);
                }
                devices.update_fc_imu_adc(&sample, &mappings);
            }
        }

        // Ingest any newly available MAG/BAR samples from the shared worker
        if let Some(handle) = worker_handles.mag_bar() {
            while let Ok(sample) = handle.try_read() {
                if let Some(mag_data) = sample.magnetometer.as_ref() {
                    if let Some(nav) = shadow_nav.as_mut() {
                        let field = [mag_data.x, mag_data.y, mag_data.z].map(f64::from);
                        nav.mag(sample.read_at, field);
                    }
                    devices.update_fc_magnetometer(mag_data);
                }
                if let Some(bar_data) = sample.barometer.as_ref() {
                    if let Some(nav) = shadow_nav.as_mut() {
                        nav.baro(sample.read_at, bar_data.pressure, bar_data.temperature);
                    }
                    devices.update_fc_barometer(bar_data);
                }
            }
        }

        // Simulated sensors from the SIL bridge, where the drivers' samples
        // would arrive
        #[cfg(feature = "sil")]
        if let Some(feed) = &sil_feed {
            for stamped in feed.poll() {
                // The bridge's clock, placed on ours by the first sample: the
                // filter sees when the sample was taken, not when it arrived
                let taken = Duration::from_secs_f64(stamped.t_s.max(0.0));
                let epoch = *sil_epoch.get_or_insert_with(|| {
                    Instant::now().checked_sub(taken).unwrap_or_else(Instant::now)
                });
                let at = epoch + taken;

                match stamped.sample {
                    sil_sensors::SilSample::Imu { accel, gyro_dps } => {
                        if let Some(nav) = shadow_nav.as_mut() {
                            nav.imu(
                                at,
                                common::comm::fc_sensors::Imu {
                                    accelerometer: common::comm::fc_sensors::Vector {
                                        x: accel[0],
                                        y: accel[1],
                                        z: accel[2],
                                    },
                                    gyroscope: common::comm::fc_sensors::Vector {
                                        x: gyro_dps[0],
                                        y: gyro_dps[1],
                                        z: gyro_dps[2],
                                    },
                                },
                            );
                        }
                    }
                    sil_sensors::SilSample::Baro {
                        pressure_pa,
                        temperature_c,
                    } => {
                        if let Some(nav) = shadow_nav.as_mut() {
                            nav.baro(at, pressure_pa, temperature_c);
                        }
                    }
                    sil_sensors::SilSample::Mag { gauss } => {
                        if let Some(nav) = shadow_nav.as_mut() {
                            nav.mag(at, gauss);
                        }
                    }
                    sil_sensors::SilSample::Lidar { id, range_m } => {
                        if let Some(nav) = shadow_nav.as_mut() {
                            nav.lidar(at, id, range_m);
                        }
                    }
                    sil_sensors::SilSample::Truth { x } => {
                        sil_truth = Some((Instant::now(), x));
                        sil_rate_history.push_back(nalgebra::Vector3::new(x[6], x[7], x[8]));
                        if sil_rate_history.len() > sil::LAG_SAMPLES {
                            sil_rate_history.pop_front();
                        }
                    }
                    sil_sensors::SilSample::Gps(gps) => {
                        if let Some(nav) = shadow_nav.as_mut() {
                            nav.gps(at, &gps);
                        }

                        devices.update_gps(gps);
                    }
                }
            }
        }

        // The flight logic, once per control period: sequences' requests in,
        // the estimate and the EC's state in, demands and requests for the EC
        // out. It is the only writer of demands while the vehicle is flying.
        if let Some(guidance) = guidance.as_mut() {
            for request in devices.take_ctv_requests() {
                guidance.request(request);
            }

            let now = Instant::now();

            guidance.set_external_demand(devices.sequence_demand_recent());
            guidance.note_estimate_age(
                shadow_nav
                    .as_ref()
                    .and_then(|nav| nav.reading(now).imu_read_at)
                    .map(|at| now.saturating_duration_since(at)),
            );

            let estimate = shadow_nav.as_ref().and_then(|nav| nav.estimate(now).ok());

            // SIL: how good the estimate is, against the plant's truth
            #[cfg(feature = "sil")]
            if let (Some(estimate), Some((at, x))) = (estimate.as_ref(), sil_truth.as_ref()) {
                if guidance.owns_ec() && now.saturating_duration_since(*at) < Duration::from_millis(50) {
                    sil_error.add(estimate, &sil::SilNav::identity().estimate(0.0, x));
                    sil_error.add_lags(&estimate.body_rate, &sil_rate_history);

                    if let Some(line) = sil_error.report(now) {
                        println!("{line}");
                    }
                }
            }

            // SIL: fly on the plant's true state, to tell the estimate from the rest
            #[cfg(feature = "sil")]
            let estimate = if runtime_config.sil_truth_nav {
                sil_truth
                    .filter(|(at, _)| now.saturating_duration_since(*at) < Duration::from_millis(50))
                    .map(|(_, x)| sil::SilNav::identity().estimate(0.0, &x))
            } else {
                estimate
            };
            let link = ec_link.as_ref().map(|link| link.snapshot()).unwrap_or_default();
            let ec_state = link.status.map(|status| status.ec_state);
            let ec = gnc::EcInput {
                connected: link.connected,
                armed: link.connected && ec_state == Some(EcState::Armed),
                safing: link.connected && ec_state == Some(EcState::Safing),
            };

            if let Some(step) = guidance.step(now, estimate, ec) {
                for line in &step.log {
                    println!("{line}");
                }

                if ctv_samples.len() >= CTV_SAMPLE_WINDOW {
                    ctv_samples.remove(0);
                }
                ctv_samples.push(step.sample.clone());

                if let (Some(link), Some(demand)) = (ec_link.as_ref(), step.demand) {
                    if let Err(reason) = link.set_demand(&demand) {
                        eprintln!("GNC demand not sent: {reason:?}");
                    }

                    #[cfg(feature = "sil")]
                    if let Some(socket) = &sil_roll {
                        let [a, b, c, d] = demand.rcs_duty;

                        let _ = socket.send(format!("R {a:.4} {b:.4} {c:.4} {d:.4}
").as_bytes());
                    }

                    #[cfg(feature = "sil")]
                    if let Some(status) = link.snapshot().status {
                        sil_apply_lag.push(&demand, &status.applied);

                        if let Some(line) = sil_apply_lag.report(guidance::PERIOD.as_secs_f64() * 1e3) {
                            println!("{line}");
                        }
                    }
                }

                if let (Some(link), Some(request)) = (ec_link.as_ref(), step.ec_request) {
                    let result = link.request(match request {
                        gnc::EcRequest::Disarm => ec_link::Request::Disarm,
                        gnc::EcRequest::Terminate => ec_link::Request::Terminate,
                    });

                    if let Err(e) = result {
                        eprintln!("GNC {request:?} not sent: {e}");
                    }
                }
            }

            devices.set_gnc_owns_ec(guidance.owns_ec());

            // Landing ends what the estimate is good for: the touchdown is a shock
            // the IMU cannot follow (it clips at its full scale and samples 2 ms
            // apart), so the velocity it integrates is off by a few tenths of a
            // metre per second, which the tight GPS gate then cannot correct. Level the
            // filter again where the vehicle stands, a moment after it settles.
            let flying = guidance.owns_ec();

            if was_flying && !flying {
                relevel_nav_at = Some(now + RELEVEL_AFTER_FLIGHT);
            } else if flying {
                relevel_nav_at = None;
            }

            was_flying = flying;

            if relevel_nav_at.is_some_and(|at| now >= at) {
                relevel_nav_at = None;

                if let Some(nav) = shadow_nav.as_mut() {
                    println!("GNC: the flight is over; the navigation filter levels again where the vehicle stands.");
                    nav.reinitialize();
                }
            }

            // What the operator's page shows, ten times a second
            if last_ctv_status.elapsed() >= Duration::from_millis(100) {
                last_ctv_status = Instant::now();

                let reading = shadow_nav.as_ref().map(|nav| nav.reading(now));
                let reading = reading.unwrap_or(shadow_nav::NavReading {
                    state: None,
                    health: shadow_nav::NavHealth::Failed("no navigation"),
                    imu_read_at: None,
                    diagnostics: [-1.0; 16],
                });
                let outside = guidance::Outside {
                    nav: shadow_nav
                        .as_ref()
                        .map_or(Err("flight logic running without navigation".to_string()), |nav| {
                            nav.estimate(now).map_err(|health| format!("{health:?}"))
                        }),
                    ec_connected: link.connected,
                    ec_state,
                    ec_safing_reason: link
                        .status
                        .filter(|status| status.ec_state == EcState::Safing)
                        .map_or_else(String::new, |status| format!("{:?}", status.safing_reason)),
                    ec_drivers_ok: link
                        .status
                        .is_some_and(|status| status.driver_faults & 0x7F7F == 0),
                    nav_state: reading.state,
                    nav_health: format!("{:?}", reading.health),
                    nav_diagnostics: reading.diagnostics,
                };
                let mut status = guidance.status(&outside);

                status.samples.clone_from(&ctv_samples);
                devices.set_ctv_status(status);
            }
        }

        // Send vehicle state to GPS worker for logging (non-blocking, may drop if
        // channel is full). If the GPS worker is not running (e.g., missing
        // hardware), fall back to logging directly from the main loop using the
        // FileLogger.
        let now = Instant::now();
        if now.duration_since(last_sent_to_gps_worker) >= LOG_INTERVAL {
            if let Some(lidars) = lidars.as_mut() {
                devices.update_lidars(lidars, now);
                for lidar in lidars.iter() {
                    let Some(sample) = lidar.navigation_sample(now) else {
                        continue;
                    };
                    if sample.quality != common::comm::MeasurementQuality::Ok
                        || now.saturating_duration_since(sample.received_at) >= lidar::STALE_AFTER
                    {
                        continue;
                    }
                    if !(1..=4).contains(&sample.sensor_id) {
                        continue;
                    }
                    let index = usize::from(sample.sensor_id - 1);
                    if index >= last_lidar_sent.len()
                        || last_lidar_sent[index] == Some((sample.sample_id, sample.received_at))
                    {
                        continue;
                    }
                    last_lidar_sent[index] = Some((sample.sample_id, sample.received_at));
                    if let Some(nav) = shadow_nav.as_mut() {
                        nav.lidar(sample.received_at, sample.sensor_id, sample.range_m);
                    }
                }
            }
            if let Some(handle) = worker_handles.gps() {
                if handle.is_running() {
                    let _ = vehicle_state_sender.try_send(devices.logged_state());
                } else if let Some(logger) = file_logger.as_ref() {
                    let _ = logger.log(devices.logged_state());
                }
            } else if let Some(logger) = file_logger.as_ref() {
                let _ = logger.log(devices.logged_state());
            }

            last_sent_to_gps_worker = now;
        }

        let now = Instant::now();
        let servo_comm_enabled = devices.servo_communication_enabled();
        let send_umbilical =
            servo_comm_enabled && now.duration_since(last_sent_to_servo) > FC_TO_SERVO_RATE;
        let send_radio = now.duration_since(last_sent_radio_to_servo) > FC_TO_SERVO_RADIO_RATE;

        if send_umbilical {
            // send servo the current umbilical telemetry (file logging removed - now
            // done in GPS worker)
            if let Err(e) = servo::push_umbilical(&socket, servo_address, devices.get_state()) {
                eprintln!("Issue in sending servo the vehicle telemetry: {e}");
            }

            last_sent_to_servo = now;
        }

        if send_radio {
            if let Err(e) = servo::push_radio(
                &radio_socket,
                servo_address,
                devices.get_state(),
                &mappings,
                &mut radio_encoder,
                &mut radio_buffer,
            ) {
                eprintln!("Issue in sending servo the radio telemetry: {e}");
            }

            last_sent_radio_to_servo = now;
        }

        if send_umbilical || send_radio {
            // Mark GPS and RECO as consumed only after every telemetry path due this
            // iteration has observed the same current state.
            devices.invalidate_gps();
            devices.invalidate_reco();
        }

        // receive telemetry
        let telemetry = device::receive(&socket);

        // process telemetry from boards
        devices.update_state(telemetry, &mappings, &socket);

        update_goldfish_system_safe_timer(
            &mut devices,
            &socket,
            &mut umbilical_drop_start,
            &mut sam_power_disabled_for_goldfish,
            &mut seen_valid_umbilical_voltage,
        );

        // updates all running sequences with the newest received data
        if let Err(e) = state::sync_sequences(&mut synchronizer, devices.get_state()) {
            println!("There was an error in synchronizing vehicle state: {e}");
        }

        let need_to_send_heartbeat =
            Instant::now().duration_since(last_heartbeat_sent) > SEND_HEARTBEAT_RATE;
        // Update board lifetimes and send heartbeats to connected boards.
        for device in devices.iter() {
            if device.is_disconnected() {
                continue;
            }

            if need_to_send_heartbeat {
                if let Err(e) = device.send_heartbeat(&socket) {
                    println!(
            "There was an error in notifying board {} at IP {} that the FC is still connected: {e}",
            device.get_board_id(),
            device.get_ip()
          );
                    continue;
                }
                last_heartbeat_sent = Instant::now();
            }
        }

        // Increment heartbeats until we reach the threshold [20], where we send a
        // board the current abort stage's abort valve states. If we are in a
        // default stage, then those are none.
        if need_to_send_heartbeat {
            for device in devices.iter_mut() {
                if device.get_num_heartbeats() <= 20 {
                    device.increment_num_heartbeats();
                }
            }
        }

        // TODO: this is not really optimal, figure out a better way to do this
        for device in devices.iter() {
            //println!("{}", device.get_num_heartbeats());
            if device.get_num_heartbeats() == 20 {
                devices.send_sams_abort_stage(&socket, &Some(device.get_board_id()));
            }
        }

        for device in devices.iter_mut() {
            if device.get_num_heartbeats() == 20 {
                device.increment_num_heartbeats();
            }
        }

        // sequences and triggers
        let sam_commands = sequence::pull_commands(&command_socket);
        let should_abort = devices.send_sam_commands(
            &socket,
            &mappings,
            sam_commands,
            &mut abort_stages,
            worker_handles.gps(),
            ec_link.as_ref(),
        );

        if should_abort {
            devices.send_sams_abort(&socket, &mut sequences);
            abort_ctv(ec_link.as_ref(), guidance.as_mut());
        }

        // Optional performance diagnostics for the main loop.
        if fc_perf_debug {
            let loop_duration = loop_start.elapsed();
            if loop_duration > Duration::from_millis(50) {
                eprintln!(
                    "FC main loop iteration took {:.2} ms",
                    loop_duration.as_secs_f64() * 1000.0
                );
            }
        }
    }
}

/// Where to look for servo: the usual ground-side hosts, or the one address in
/// `FC_SERVO_ADDRESS` (`host:port`), for running servo on this machine in a
/// simulation.
fn servo_addresses() -> Vec<String> {
    match env::var("FC_SERVO_ADDRESS") {
        Ok(address) if !address.trim().is_empty() => vec![address.trim().to_string()],
        _ => SERVO_SOCKET_ADDRESSES
            .iter()
            .map(|(host, port)| format!("{host}:{port}"))
            .collect(),
    }
}

/// A CTV command from the operations page. The EC commands go straight to the
/// link; the flight ones go through the flight logic, which decides if they
/// apply (a start needs the pre-flight checks to pass and the EC armed).
/// Control periods the status carries for the plots: 200 ms at the 100 Hz
/// control rate, twice the interval servo forwards the telemetry at.
/// How long after a flight ends the navigation filter is leveled again
const RELEVEL_AFTER_FLIGHT: Duration = Duration::from_millis(1500);
const CTV_SAMPLE_WINDOW: usize = 20;

fn handle_ctv_command(
    command: common::comm::ctv::CtvOperatorCommand,
    link: Option<&EcLinkHandle>,
    guidance: Option<&mut guidance::Guidance>,
    shadow_nav: Option<&mut shadow_nav::ShadowNav>,
) {
    use common::comm::ctv::CtvOperatorCommand as Command;

    println!("CTV operator command: {command:?}");

    let ec_request = |request: ec_link::Request| match link {
        Some(link) => {
            if let Err(e) = link.request(request) {
                eprintln!("CTV {request:?} not sent to the EC: {e}");
            }
        }
        None => eprintln!("CTV {request:?} dropped: the EC link isn't running."),
    };

    match command {
        Command::ArmEc => {
            // the EC only stays armed while demands keep coming: start them
            // first, and keep them coming until the flight starts
            if let Some(guidance) = guidance {
                guidance.request(guidance::Request::Keepalive(true));
                // after a landing the flight logic is back to idle for the next flight
                // (the demand stream only runs while it is idle or armed)
                guidance.request(guidance::Request::Rearm);
            }

            ec_request(ec_link::Request::Arm);
        }
        Command::DisarmEc => {
            if !device::ctv_command_allowed(
                &common::comm::ctv::CtvControlMessage::Disarm,
                guidance.as_ref().is_some_and(|g| g.owns_ec()),
            ) {
                eprintln!("CTV disarm refused: the flight logic is commanding the EC.");
                return;
            }
            if let Some(guidance) = guidance {
                guidance.request(guidance::Request::Keepalive(false));
            }

            ec_request(ec_link::Request::Disarm);
        }
        Command::ClearSafing => {
            ec_request(ec_link::Request::ClearSafing);

            // the flight logic leaves Safed with the EC, ready for a new start
            if let Some(guidance) = guidance {
                guidance.request(guidance::Request::Reset);
            }
        }
        Command::StartFlight => match guidance {
            Some(guidance) => guidance.request(guidance::Request::Start),
            None => eprintln!("CTV start refused: the flight logic is not running (--gnc-gains)."),
        },
        Command::StartHop { name, gains } => match guidance {
            Some(guidance) => guidance.request(guidance::Request::StartHop { name, gains }),
            None => eprintln!("CTV start refused: the flight logic is not running (--gnc-gains)."),
        },
        Command::AbortLand => abort_ctv(link, guidance),
        Command::ReinitNav => {
            // the controller flies on this estimate: not while it is flying
            if guidance.as_ref().is_some_and(|g| g.owns_ec()) {
                eprintln!("CTV navigation re-initialize refused: the vehicle is flying.");
            } else if let Some(nav) = shadow_nav {
                nav.reinitialize();
            } else {
                eprintln!("CTV navigation re-initialize dropped: shadow navigation is off.");
            }
        }
        Command::Terminate => {
            if let Some(guidance) = guidance {
                guidance.request(guidance::Request::Terminate);
            }

            ec_request(ec_link::Request::Terminate);
        }
        // which hop the next start flies; the flight logic refuses it unless idle or landed
        Command::SelectGains(index) => match guidance {
            Some(guidance) => {
                let ec_disarmed = link.is_some_and(|link| {
                    let snapshot = link.snapshot();
                    snapshot.connected
                        && snapshot.status.is_some_and(|status| status.ec_state == EcState::Disarmed)
                        && snapshot.status_at.is_some_and(|at| at.elapsed() <= Duration::from_millis(50))
                });
                guidance.request(guidance::Request::SelectGains { index, ec_disarmed });
            }
            None => eprintln!("CTV gain selection refused: the flight logic is not running (--gnc-gains)."),
        },
    }
}

/// What an FC abort does to the CTV. In flight the vehicle lands itself: the
/// flight logic aborts to land. Otherwise the EC is safed, which an abort never
/// did before: the EC used to find out only when the demands stopped.
fn abort_ctv(link: Option<&EcLinkHandle>, guidance: Option<&mut guidance::Guidance>) {
    if let Some(guidance) = guidance {
        if guidance.owns_ec() {
            guidance.request(guidance::Request::Abort);

            return;
        }

        guidance.request(guidance::Request::Terminate);
    }

    if let Some(link) = link {
        if let Err(e) = link.request(ec_link::Request::Terminate) {
            eprintln!("Abort: Terminate not sent to the EC: {e}");
        }
    }
}

/// Starts the engine controller link on its own thread. The EC address can be
/// overridden with `FC_EC_ADDRESS` (e.g. `127.0.0.1:8378` for the fake EC).
fn start_ec_link() -> Option<EcLinkHandle> {
    let default_ec = SocketAddr::from((EC_ADDRESS, EC_PORT));
    let ec = match env::var("FC_EC_ADDRESS") {
        Ok(address) => address.parse().unwrap_or_else(|_| {
            eprintln!("FC_EC_ADDRESS '{address}' isn't an IP:port, using {default_ec}.");
            default_ec
        }),
        Err(_) => default_ec,
    };

    // Session and boot IDs only need to differ between FC runs.
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let random = wyhash::wyhash(&now.to_le_bytes(), u64::from(std::process::id()));
    let session_id = (random as u32) | 1;
    let fc_boot_id = (random >> 32) as u32;
    // Placeholder run ID until the FC run manager exists.
    let run_id = session_id;

    let bind = SocketAddr::from(([0, 0, 0, 0], FC_PORT));
    match ec_link::spawn(bind, ec, LinkConfig::new(session_id, fc_boot_id, run_id)) {
        Ok(handle) => {
            println!("EC link started: UDP {FC_PORT} <-> EC at {ec}.");
            Some(handle)
        }
        Err(e) => {
            eprintln!(
                "Couldn't start the EC link on UDP {FC_PORT}: {e}. CTV commands will be dropped."
            );
            None
        }
    }
}

/// Pulls data from Servo, if available.
/// # Error Handling
///
/// ## FC-Servo Connection Dropped
/// If the connection between the FC and Servo was severed, the connection
/// will tried to be re-established. If a new connection is successfully
/// established, servo_stream and servo_address will be set to mirror the
/// change. Otherwise, a notification will be printed to the terminal and None
/// will be returned.
///
/// ## Servo Message Deserialization Fails
/// If postcard returns an error during message deserialization, None will be
/// returned.
///
/// ## Transport Layer failed
/// If reading from servo_stream is not possible, None will be returned.
fn get_servo_data(
    servo_stream: &mut TcpStream,
    servo_frames: &mut servo::FrameReader,
    servo_address: &mut SocketAddr,
    last_received_from_servo: &mut Instant,
    aborted: &mut bool,
    devices: &mut Devices,
) -> Option<FlightControlMessage> {
    // If we've been instructed to permanently stop communicating with servo after
    // a disconnect, short-circuit immediately.
    if !devices.servo_communication_enabled() {
        return None;
    }

    let servo_disconnect_abort_enabled = devices.servo_disconnect_abort_enabled();

    match servo_frames.pull(servo_stream) {
        Ok(message) => {
            *last_received_from_servo = Instant::now();
            message
        }
        Err(e) => {
            eprintln!("Issue in pulling data from Servo: {e}");

            match e {
                ServoError::ServoDisconnected => {
                    if servo_disconnect_abort_enabled {
                        eprintln!("Attempting to reconnect to servo... ");

                        match servo::establish(
                            &servo_addresses(),
                            Some(servo_address),
                            SERVO_RECONNECT_RETRY_COUNT,
                            SERVO_RECONNECT_TIMEOUT,
                        ) {
                            Ok(s) => {
                                (*servo_stream, *servo_address) = s;
                                servo_frames.reset();
                                *last_received_from_servo = Instant::now();
                                *aborted = false;
                                eprintln!("Connection successfully re-established.");
                            }
                            Err(e) => {
                                eprintln!(
                                    "Connection could not be re-established: {e}. Continuing..."
                                );
                            }
                        };
                    } else {
                        eprintln!(
              "Servo disconnected, but monitoring is disabled; ceasing further communication with servo."
            );
                        // Once we've seen a disconnect with monitoring disabled, stop all
                        // future attempts to reconnect to, pull from, or push
                        // telemetry to servo.
                        devices.set_servo_communication_enabled(false);
                    }
                }
                ServoError::DeserializationFailed(_) => {}
                ServoError::TransportFailed(_) => {}
                ServoError::CompressionFailed(_) => {}
                ServoError::BufferTooSmall => {}
            };

            None
        }
    }
}

/// Goldfish system safe timer.
///
/// We monitor the BMS umbilical bus voltage. When it drops to 0 V, we start a
/// timer. If the timer exceeds GOLDFISH_SYSTEM_SAFE_TIMER while the umbilical
/// bus remains at 0 V, we disable SAM power via the BMS. If the umbilical bus
/// voltage becomes > 0 V before the timer elapses, we reset the timer and do
/// nothing.
fn update_goldfish_system_safe_timer(
    devices: &mut Devices,
    socket: &UdpSocket,
    umbilical_drop_start: &mut Option<Instant>,
    sam_power_disabled_for_goldfish: &mut bool,
    seen_valid_umbilical_voltage: &mut bool,
) {
    let umbilical_voltage = devices.get_state().bms.umbilical_bus.voltage;
    // If we have ever seen a voltage at or above the threshold, consider the
    // umbilical bus "real" and allow the Goldfish timer to operate.
    if umbilical_voltage >= UMBILICAL_BUS_VOLTAGE_THRESHOLD {
        *seen_valid_umbilical_voltage = true;
    }

    // If we've never seen a valid umbilical voltage, we're likely in a
    // ground-only configuration with no umbilical connected. In that case, skip
    // the Goldfish timer entirely to avoid unintentionally depowering SAMs.
    if *seen_valid_umbilical_voltage {
        if umbilical_voltage < UMBILICAL_BUS_VOLTAGE_THRESHOLD {
            match umbilical_drop_start {
                None => {
                    *umbilical_drop_start = Some(Instant::now());
                    *sam_power_disabled_for_goldfish = false;
                    println!(
            "Umbilical bus voltage dropped to {} V; starting Goldfish system safe timer ({} s).",
            umbilical_voltage,
            GOLDFISH_SYSTEM_SAFE_TIMER.as_secs()
          );
                }
                Some(start) => {
                    if !*sam_power_disabled_for_goldfish
                        && Instant::now().duration_since(*start) > GOLDFISH_SYSTEM_SAFE_TIMER
                    {
                        println!(
              "Umbilical bus has been at {} V for at least {} s; disabling SAM power via BMS.",
              umbilical_voltage,
              GOLDFISH_SYSTEM_SAFE_TIMER.as_secs()
            );
                        devices.send_bms_command(socket, bms::Command::SamLoadSwitch(false));
                        *sam_power_disabled_for_goldfish = true;
                    }
                }
            }
        } else {
            if umbilical_drop_start.is_some() {
                println!(
                    "Umbilical bus voltage restored to {} V; resetting Goldfish system safe timer.",
                    umbilical_voltage
                );
            }
            *umbilical_drop_start = None;
            *sam_power_disabled_for_goldfish = false;
        }
    }
}

fn start_abort_stage_process(
    abort_stages: &mut AbortStages,
    mappings: &Mappings,
    sequences: &mut Sequences,
    devices: &mut Devices,
) {
    // if any abort stage sequences exist, kill them
    for (name, sequence) in &mut *sequences {
        if name == "AbortStage" {
            if let Err(e) = sequence.kill() {
                println!("Couldn't kill AbortStage sequence in preperation for starting new AbortStage sequence: {e}");
                return;
            }
        }
    }
    sequences.remove_entry("AbortStage");

    let abort_stage_body = r#"
import time
while True:
    try:
        if aborted_in_this_stage() == False and eval(curr_abort_condition()) == True:
            #print("ABORTING")
            abort()
    except Exception as e:
        print("ERROR:", e)
    wait_for(10*ms)
"#;

    // create abort stage and store in abort_stages
    let default_stage = AbortStage {
        name: "DEFAULT".to_string(),
        abort_condition: "False".to_string(), // never abort in this situation?
        aborted: false,
        valve_safe_states: HashMap::new(),
    };
    abort_stages.push(default_stage.clone());

    devices.set_abort_stage(&default_stage);

    let abort_stage_seq = Sequence {
        name: "AbortStage".to_string(),
        script: abort_stage_body.to_string(),
    };
    sequence::execute(mappings, &abort_stage_seq, sequences);
}

/// Starts the GMEKF in shadow mode if `--shadow-nav` is set. Any problem
/// (bad config file, unwritable log) leaves it off instead of stopping the
/// flight computer.
fn start_shadow_nav(config: &RuntimeConfig) -> Option<shadow_nav::ShadowNav> {
    if !config.shadow_nav {
        return None;
    }
    let settings = match &config.shadow_nav_config {
        Some(path) => match shadow_nav::ShadowNavConfig::from_file(path) {
            Ok(settings) => settings,
            Err(e) => {
                eprintln!("shadow-nav: {e}. Shadow navigation is off.");
                return None;
            }
        },
        None => shadow_nav::ShadowNavConfig::default(),
    };
    let log_dir = config
        .logger_config
        .log_dirs
        .first()
        .cloned()
        .unwrap_or_else(|| std::path::PathBuf::from("."));
    match shadow_nav::ShadowNav::spawn(settings, &log_dir) {
        Ok(nav) => {
            println!("Shadow navigation on: GMEKF logged only, not used for control.");
            Some(nav)
        }
        Err(e) => {
            eprintln!("shadow-nav: {e}. Shadow navigation is off.");
            None
        }
    }
}

/// Starts the GPS/RECO worker.
fn start_gps_worker(
    plan: WorkerConfig,
    vehicle_state_receiver: mpsc::Receiver<VehicleState>,
    file_logger_sender: Option<mpsc::SyncSender<TimestampedVehicleState>>,
    print_gps: bool,
) -> Option<GpsHandle> {
    if !plan.gps_reco_enabled() {
        println!("GPS/RECO worker disabled by runtime configuration.");
        return None;
    }

    match gps::GpsManager::spawn(
        1,
        None,
        vehicle_state_receiver,
        file_logger_sender,
        print_gps,
    ) {
        Ok(handle) => {
            println!("GPS worker started successfully on I2C bus 1.");
            if print_gps {
                println!("GPS data printing enabled (rate: ~1Hz)");
            }
            Some(handle)
        }
        Err(e) => {
            eprintln!("Failed to start GPS/RECO worker: {e}. Continuing without GPS/RECO.");
            None
        }
    }
}

/// Starts the MAG/BAR worker.
fn start_mag_bar_worker(plan: WorkerConfig) -> Option<SensorHandle<MagBarSample>> {
    if !plan.mag_bar_enabled() {
        println!("MAG/BAR worker disabled by runtime configuration.");
        return None;
    }

    if !plan.magnetometer_enabled() {
        println!("Magnetometer disabled by runtime configuration.");
    }

    if !plan.barometer_enabled() {
        println!("Barometer disabled by runtime configuration.");
    }

    match sensors::spawn_mag_bar_worker(plan.magnetometer_enabled(), plan.barometer_enabled()) {
        Ok(handle) => {
            match (plan.magnetometer_enabled(), plan.barometer_enabled()) {
                (true, true) => {
                    println!("MAG+BAR worker started successfully on SPI0.");
                }
                (false, true) => {
                    println!("BAR-only worker started successfully on SPI0.");
                }
                (true, false) => {
                    println!("MAG-only worker started successfully on SPI0.");
                }
                (false, false) => unreachable!(),
            }
            Some(handle)
        }
        Err(e) => {
            eprintln!(
                "Failed to start MAG/BAR worker: {e}. Continuing without enabled MAG/BAR sensors."
            );
            None
        }
    }
}

/// Starts the IMU/ADC worker.
fn start_imu_adc_worker(plan: WorkerConfig) -> Option<SensorHandle<ImuAdcSample>> {
    if !plan.imu_enabled() {
        println!("IMU disabled by runtime configuration. Starting ADC-only worker.");
    }

    match spawn_imu_adc_worker(plan.imu_enabled()) {
        Ok(handle) => {
            println!("FC ADC worker started on SPI5.");
            Some(handle)
        }
        Err(e) => {
            eprintln!(
                "Failed to start FC IMU/ADC worker: {e:?}. Continuing without FC IMU/rails."
            );
            None
        }
    }
}

/// Starts all FC-local runtime workers from the computed worker plan.
fn start_runtime_workers(
    plan: WorkerConfig,
    vehicle_state_receiver: mpsc::Receiver<VehicleState>,
    file_logger_sender: Option<mpsc::SyncSender<TimestampedVehicleState>>,
    print_gps: bool,
) -> WorkerHandles {
    if plan.desktop_mode() {
        println!(
      "Desktop mode enabled. Skipping GPS/RECO, magnetometer, barometer, IMU, ADC, and LiDAR worker startup."
    );
        return WorkerHandles {
            gps_handle: None,
            mag_bar_handle: None,
            imu_adc_handle: None,
        };
    }

    WorkerHandles {
        gps_handle: start_gps_worker(plan, vehicle_state_receiver, file_logger_sender, print_gps),
        mag_bar_handle: start_mag_bar_worker(plan),
        imu_adc_handle: start_imu_adc_worker(plan),
    }
}

/// Checks if python3 and the passed python modules exist.
fn check_python_dependencies(
    dependencies: &[&str],
    python_path: Option<&OsStr>,
) -> Result<(), Vec<String>> {
    let mut imports = vec!["".to_string()];

    for dependency in dependencies {
        if *dependency == "common" {
            imports.push(format!(
        "import common, sys; sys.exit(0 if getattr(common, '__layout_fingerprint__', None) == '{}' else 1)",
        common::LAYOUT_FINGERPRINT
      ));
        } else {
            imports.push(format!("import {}", dependency));
        }
    }

    let mut missing_imports = Vec::new();
    for (i, statement) in imports.iter().enumerate() {
        let mut command = Command::new("python3");
        command.args(["-c", statement.as_str()]);

        if let Some(path) = python_path {
            command.env("PYTHONPATH", path);
        }

        let dependency_check = command.output().unwrap().status.code().unwrap();

        match dependency_check {
      0 => {}
      127 => return Err(vec!["python3".to_string()]),
      _ if dependencies[i - 1] == "common" => {
        missing_imports.push(
          "common (missing or stale common.so; rebuild the Python module so its layout fingerprint matches Flight)"
            .to_string(),
        )
      }
      _ => missing_imports.push(dependencies[i - 1].to_string()),
    };
    }

    if missing_imports.is_empty() {
        Ok(())
    } else {
        Err(missing_imports)
    }
}
