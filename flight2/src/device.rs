use std::{
    collections::HashMap,
    fmt, io,
    net::{IpAddr, SocketAddr, UdpSocket},
    ops::Deref,
    time::{Duration, Instant},
};

use common::comm::{
    bms,
    ctv::CtvControlMessage,
    fc_sensors,
    flight::{DataMessage, SequenceDomainCommand},
    lidar::is_lidar_measurement,
    reco::{
        GuiCommand as SharedRecoCommand, SequenceCommand as RecoSequenceCommand, TargetedGuiCommand,
    },
    sam::SamControlMessage,
    AbortStage, AbortStageConfig, CompositeValveState, GpsState, Measurement, NodeMapping,
    RecoState, SensorType, Statistics, ValveAction, ValveState, VehicleState,
};
use lis2mdl::MagnetometerData;

use crate::{
    ctv_allocation::Allocation,
    ec_link::{EcLinkHandle, Request},
    gps::{GpsHandle, RecoControlMessage},
    lidar::Lidar,
    sensors::{BarometerData, ImuAdcSample},
    sequence::Sequences,
    state::process_flight_pt_data,
    Ingestible, DECAY, DEVICE_COMMAND_PORT, TIME_TO_LIVE,
};

pub(crate) type Mappings = Vec<NodeMapping>;
pub(crate) type AbortStages = Vec<AbortStage>;

#[derive(Clone)]
pub(crate) struct Device {
    id: String,
    address: SocketAddr,
    last_recieved: Instant,
    num_heartbeats: u32,
}

impl Device {
    fn new(id: String, address: SocketAddr) -> Self {
        Device {
            id,
            address,
            last_recieved: Instant::now(),
            num_heartbeats: 0,
        }
    }

    /// Should be ran whenever data is received from a board to update.
    pub(crate) fn reset_timer(&mut self) {
        if self.is_disconnected() {
            println!("{} at {} reconnected!", self.address.ip(), self.id);
        }

        self.last_recieved = Instant::now();
    }

    pub(crate) fn send_heartbeat(&self, socket: &UdpSocket) -> Result<()> {
        let mut buf: [u8; 1024] = [0; 1024];
        let serialized = postcard::to_slice(&DataMessage::FlightHeartbeat, &mut buf)
            .map_err(Error::SerializationFailed)?;
        socket
            .send_to(serialized, self.address)
            .map_err(Error::TransportFailed)?;

        Ok(())
    }

    pub(crate) fn is_disconnected(&self) -> bool {
        Instant::now().duration_since(self.last_recieved) > TIME_TO_LIVE
    }

    /// Sends data to the device via a given socket.
    pub(crate) fn send(&self, socket: &UdpSocket, buf: &[u8]) -> Result<()> {
        socket
            .send_to(buf, (self.address.ip(), DEVICE_COMMAND_PORT))
            .map_err(Error::TransportFailed)?;
        Ok(())
    }

    pub(crate) fn get_board_id(&self) -> &String {
        &self.id
    }

    pub(crate) fn get_ip(&self) -> IpAddr {
        self.address.ip()
    }

    pub(crate) fn get_num_heartbeats(&self) -> u32 {
        self.num_heartbeats
    }

    pub(crate) fn increment_num_heartbeats(&mut self) {
        self.num_heartbeats += 1;
    }
}

pub(crate) struct Devices {
    devices: Vec<Device>,
    state: VehicleState,
    last_updates: HashMap<String, Instant>,
    /// Whether the FC should abort on servo disconnect.
    servo_disconnect_abort_enabled: bool,
    /// Whether we are still actively communicating with servo (pulling data
    /// and pushing telemetry).
    servo_communication_enabled: bool,
    /// The instant CTV flight was started via CtvStartFlight command.
    /// `None` until a sequence triggers the start.
    flight_start: Option<Instant>,
    /// What sequences asked of the flight logic since the main loop last
    /// looked (start flight, terminate).
    ctv_requests: Vec<crate::guidance::Request>,
    /// The flight logic is commanding the EC, so sequences may not.
    gnc_owns_ec: bool,
    /// When a sequence last commanded the EC with a demand.
    last_ctv_demand: Option<Instant>,
}

impl Devices {
    /// Whether a sequence has commanded the EC with a demand in the last
    /// 150 ms, so it has the EC's demand stream.
    pub(crate) fn sequence_demand_recent(&self) -> bool {
        self.last_ctv_demand
            .is_some_and(|at| at.elapsed() < Duration::from_millis(150))
    }

    /// Publishes what the CTV flight logic is doing in the telemetry.
    pub(crate) fn set_ctv_status(&mut self, status: common::comm::ctv::CtvStatus) {
        self.state.ctv = status;
    }

    /// The vehicle state for the logs: without the plot samples, which are for the
    /// operator's display and would be most of every row.
    pub(crate) fn logged_state(&self) -> VehicleState {
        let mut state = self.state.clone();

        state.ctv.samples.clear();

        state
    }
}

impl Devices {
    /// Creates an empty set to hold Devices
    pub(crate) fn new() -> Self {
        Devices {
            devices: Vec::new(),
            state: VehicleState::new(),
            last_updates: HashMap::new(),
            servo_disconnect_abort_enabled: true,
            servo_communication_enabled: true,
            flight_start: None,
            ctv_requests: Vec::new(),
            gnc_owns_ec: false,
            last_ctv_demand: None,
        }
    }

    /// The requests sequences made of the flight logic since the last call.
    pub(crate) fn take_ctv_requests(&mut self) -> Vec<crate::guidance::Request> {
        std::mem::take(&mut self.ctv_requests)
    }

    /// Tells the sequences' CTV commands whether the flight logic has the EC.
    /// While it does, `Ctv.control` and `Ctv.actuators` are refused.
    pub(crate) fn set_gnc_owns_ec(&mut self, owns: bool) {
        self.gnc_owns_ec = owns;
    }

    /// Update flight-computer-local IMU and ADC data into the
    /// VehicleState
    pub(crate) fn update_fc_imu_adc(&mut self, sample: &ImuAdcSample, mappings: &Mappings) {
        if let Some(imu) = sample.imu {
            self.state.fc_sensors.imu = imu;
        }
        self.state.fc_sensors.adc = sample.adc;
        process_flight_pt_data(&mut self.state, sample.adc.current_loop_pt, mappings);
    }

    pub(crate) fn update_fc_magnetometer(&mut self, mag: &MagnetometerData) {
        self.state.fc_sensors.magnetometer = fc_sensors::Vector {
            x: mag.x as f64,
            y: mag.y as f64,
            z: mag.z as f64,
        };
    }

    pub(crate) fn update_fc_barometer(&mut self, bar: &BarometerData) {
        self.state.fc_sensors.barometer = fc_sensors::Barometer {
            temperature: bar.temperature,
            pressure: bar.pressure,
        };
    }

    pub(crate) fn update_lidars(&mut self, lidars: &mut [Lidar], now: Instant) {
        for lidar in lidars {
            lidar.publish(&mut self.state.sensor_readings, now);
        }
    }

    /// Inserts a device into the set, overwriting an existing device.
    /// Overwriting a device replaces all of its associated data, as if it were
    /// connecting for the first time. Returns a reference to the newly inserted
    /// device and the overwritten device, if it existed.
    pub(crate) fn register_device(&mut self, id: &str, address: SocketAddr) -> Option<Device> {
        let device = Device::new(id.to_string(), address);

        if let Some(copy) = self.devices.iter_mut().find(|d| d.id == device.id) {
            let old = copy.clone();
            *copy = device;
            Some(old)
        } else {
            self.devices.push(device);
            None
        }
    }

    /// should be ran whenever data is sent
    /// TODO: INTEGRATE THIS WITH THE MAIN DATA
    pub(crate) fn update_last_updates(&mut self) {
        let now = Instant::now();

        for (name, stats) in &mut self.state.rolling {
            if !self.last_updates.contains_key(name.as_str()) {
                continue;
            }

            let last_update_time = *self
                .last_updates
                .get(name.as_str())
                .expect("Already checked if it existed. This should not happen.");

            stats.time_since_last_update = now.duration_since(last_update_time).as_secs_f64();
        }
    }

    /// Updates the VehicleState struct with the newly recieved board telemetry
    pub(crate) fn update_state(
        &mut self,
        telemetry: Vec<(SocketAddr, DataMessage)>,
        mappings: &Mappings,
        socket: &UdpSocket,
    ) {
        for (address, message) in telemetry {
            match message {
                DataMessage::FlightHeartbeat => continue,
                DataMessage::Bms(ref id, _) | DataMessage::Sam(ref id, _) => {
                    let Some(device) = self.devices.iter_mut().find(|d| d.id == *id) else {
                        println!(
                            "Received data from a device that hasn't been registered. Ignoring..."
                        );
                        continue;
                    };

                    // TODO: Comment out moving averages
                    let now = Instant::now();
                    let mut delta_time = Duration::new(0, 0);

                    match self.last_updates.get_mut(id) {
                        Some(last_update) => {
                            delta_time = now - *last_update;
                            *last_update = now;
                        }
                        None => {
                            self.last_updates.insert(id.clone(), now);
                        }
                    };

                    match self.state.rolling.get_mut(id) {
                        Some(stat) => {
                            stat.rolling_average = stat.rolling_average.mul_f64(DECAY)
                                + delta_time.mul_f64(1.0 - DECAY);
                            stat.delta_time = delta_time;
                        }
                        None => {
                            self.state.rolling.insert(
                                id.clone(),
                                Statistics {
                                    ..Default::default()
                                },
                            );
                        }
                    }

                    device.reset_timer();
                }
                DataMessage::Identity(ref id) => {
                    if let Err(e) = handshake(&address, socket) {
                        println!("Connection with {id} couldn't be established: {e}");
                    } else {
                        println!("Connection established with {id}.");
                        if let Some(old_device) = self.register_device(id, address) {
                            println!(
                                "Overwrote data of previously registered {id} at {}",
                                old_device.address.ip()
                            );
                        }
                    }

                    continue;
                }
            }

            message.ingest(&mut self.state, mappings);
        }
    }

    pub(crate) fn sync_configured_valves(&mut self, mappings: &Mappings) {
        let configured_valves = mappings
            .iter()
            .filter(|mapping| mapping.sensor_type == SensorType::Valve)
            .map(|mapping| mapping.text_id.clone())
            .collect::<std::collections::HashSet<_>>();

        self.state
            .valve_states
            .retain(|valve_name, _| configured_valves.contains(valve_name));

        for valve_name in configured_valves {
            self.state
                .valve_states
                .entry(valve_name)
                .or_insert(CompositeValveState {
                    commanded: ValveState::Undetermined,
                    actual: ValveState::Undetermined,
                });
        }

        let configured_sensors = mappings
            .iter()
            .filter_map(|mapping| Some((mapping.text_id.clone(), mapping.sensor_type.unit()?)))
            .collect::<HashMap<_, _>>();

        self.state.sensor_readings.retain(|sensor_name, _| {
            is_lidar_measurement(sensor_name) || configured_sensors.contains_key(sensor_name)
        });

        for (sensor_name, unit) in configured_sensors {
            self.state
                .sensor_readings
                .entry(sensor_name)
                .or_insert(Measurement {
                    value: 0.0,
                    unit,
                    ..Default::default()
                });
        }
    }

    /// Sends a message on a socket to a board with id `destination`
    fn serialize_and_send<T: serde::ser::Serialize>(
        &self,
        socket: &UdpSocket,
        destination: &str,
        message: &T,
    ) -> std::result::Result<(), String> {
        let mut buf: [u8; 1024] = [0; 1024];

        let Some(device) = self.devices.iter().find(|d| d.id == *destination) else {
            return Err(
                "Tried to sent a message to a board that hasn't been connected yet.".to_string(),
            );
        };

        if let Err(e) = postcard::to_slice::<T>(message, &mut buf) {
            return Err(format!("Couldn't serialize message: {e}"));
        };

        if let Err(e) = device.send(socket, &buf) {
            return Err(format!("Couldn't send message to {destination}: {e}"));
        };

        Ok(())
    }

    /// Send `commands` to the SAMs.
    pub(crate) fn send_sam_commands(
        &mut self,
        socket: &UdpSocket,
        mappings: &Mappings,
        commands: Vec<SequenceDomainCommand>,
        abort_stages: &mut AbortStages,
        gps_handle: Option<&GpsHandle>,
        ec_link: Option<&EcLinkHandle>,
    ) -> bool {
        let mut should_abort = false;

        for command in commands {
            match command {
                SequenceDomainCommand::ActuateValve { valve, state } => {
                    let Some(mapping) = mappings.iter().find(|m| m.text_id == valve) else {
                        eprintln!("Failed to actuate valve: mapping '{valve}' is not defined.");
                        continue;
                    };

                    let closed = state == ValveState::Closed;
                    let normally_closed = mapping.normally_closed.unwrap_or(true);
                    let powered = closed != normally_closed;

                    if let Some(existing) = self.state.valve_states.get_mut(&valve) {
                        existing.commanded = state;
                    } else {
                        self.state.valve_states.insert(
                            valve,
                            CompositeValveState {
                                commanded: state,
                                actual: ValveState::Undetermined,
                            },
                        );
                    }

                    let command = SamControlMessage::ActuateValve {
                        channel: mapping.channel,
                        powered,
                    };

                    if let Err(msg) = self.serialize_and_send(socket, &mapping.board_id, &command) {
                        println!("{}", msg);
                    }
                }

                SequenceDomainCommand::CreateAbortStage {
                    stage_name,
                    abort_condition,
                    valve_safe_states,
                } => {
                    self.create_abort_stage(
                        mappings,
                        abort_stages,
                        AbortStageConfig {
                            stage_name,
                            abort_condition,
                            valve_safe_states,
                        },
                    );
                }

                // TODO: should we not allow setting an abort stage if we already in
                // that abort stage?
                SequenceDomainCommand::SetAbortStage { stage_name } => {
                    self.handle_setting_abort_stage(socket, stage_name, abort_stages);
                }

                SequenceDomainCommand::RecoCommand(reco_command) => {
                    self.handle_sequence_reco_message(gps_handle, reco_command);
                }

                SequenceDomainCommand::LaunchLugArm {
                    sam_hostname,
                    should_enable,
                } => {
                    self.send_sams_toggle_launch_lug_arm(socket, sam_hostname, should_enable);
                }
                SequenceDomainCommand::LaunchLugDetonate {
                    sam_hostname,
                    should_enable,
                } => {
                    self.send_sams_toggle_launch_lug_detonate(socket, sam_hostname, should_enable);
                }
                SequenceDomainCommand::CameraEnable { should_enable } => {
                    self.send_sams_toggle_camera(socket, should_enable);
                }
                SequenceDomainCommand::SetServoDisconnectMonitoring { enabled } => {
                    self.servo_disconnect_abort_enabled = enabled;
                    if enabled {
                        // When monitoring is re-enabled, also allow the FC to resume
                        // communicating with servo. The main loop will handle
                        // reconnecting on the next pull attempt if needed.
                        self.servo_communication_enabled = true;
                    }
                    println!(
                        "Abort on servo disconnect set to {}.",
                        if enabled { "enabled" } else { "disabled" }
                    );
                }
                // TODO: shouldn't we break out of the loop here? if we receive an abort
                // command why are we not flushing commands that come in after
                SequenceDomainCommand::Abort => should_abort = true,
                SequenceDomainCommand::ClearAbortStatus => {
                    self.send_sams_clear_abort_status(socket);
                }
                SequenceDomainCommand::CtvStartFlight => {
                    self.flight_start = Some(Instant::now());
                    self.ctv_requests.push(crate::guidance::Request::Start);
                    println!("CTV flight start requested.");
                }
                SequenceDomainCommand::CtvControl { control_vector } => {
                    if !self.gnc_owns_ec {
                        self.last_ctv_demand = Some(Instant::now());
                    }

                    handle_ctv_message(
                        ec_link,
                        CtvControlMessage::Control(control_vector),
                        self.gnc_owns_ec,
                    );
                }
                SequenceDomainCommand::CtvLink { message } => {
                    match message {
                        CtvControlMessage::Terminate => {
                            self.ctv_requests.push(crate::guidance::Request::Terminate);
                            self.ctv_requests.push(crate::guidance::Request::Keepalive(false));
                        }
                        // the EC can only be armed with demands flowing
                        CtvControlMessage::Arm => {
                            self.ctv_requests.push(crate::guidance::Request::Keepalive(true));
                        }
                        CtvControlMessage::Disarm if !self.gnc_owns_ec => {
                            self.ctv_requests.push(crate::guidance::Request::Keepalive(false));
                        }
                        CtvControlMessage::Actuators(_) if !self.gnc_owns_ec => {
                            self.last_ctv_demand = Some(Instant::now());
                        }
                        _ => {}
                    }

                    handle_ctv_message(ec_link, message, self.gnc_owns_ec);
                }
            }
        }

        should_abort
    }

    /// Returns the elapsed time since CTV flight was started via
    /// `CtvStartFlight`, or `None` if it hasn't started yet.
    #[expect(
        dead_code,
        reason = "Not used currently, but should be used in the future"
    )]
    pub(crate) fn flight_elapsed(&self) -> Option<Duration> {
        self.flight_start.map(|start| Instant::now() - start)
    }

    /// Enqueues a RECO command for the RECO worker to process.
    /// These are commands that are not part of the normal flight-reco
    /// communication, rather more specific commands.
    pub(crate) fn enqueue_reco_command(
        &self,
        gps_handle: Option<&GpsHandle>,
        reco_command: RecoControlMessage,
        label: &str,
    ) {
        if let Some(gps_handle) = gps_handle {
            if gps_handle.send_reco_control(reco_command).is_err() {
                eprintln!("Failed to enqueue {label} command for RECO worker.");
            }
        } else {
            eprintln!("Received {label} command, but RECO worker is not initialized.");
        }
    }

    /// Handles a RECO command sent from the GUI path.
    pub(crate) fn handle_gui_reco_command(
        &self,
        gps_handle: Option<&GpsHandle>,
        command: TargetedGuiCommand,
    ) {
        let TargetedGuiCommand { target, command } = command;
        let (reco_command, label) = match command {
            SharedRecoCommand::ProcessNoiseMatrix(process_noise_matrix) => (
                RecoControlMessage::ProcessNoiseMatrix {
                    target,
                    matrix: process_noise_matrix,
                },
                "RecoProcessNoiseMatrix",
            ),
            SharedRecoCommand::MeasurementNoiseMatrix(measurement_noise_matrix) => (
                RecoControlMessage::MeasurementNoiseMatrix {
                    target,
                    matrix: measurement_noise_matrix,
                },
                "RecoMeasurementNoiseMatrix",
            ),
            SharedRecoCommand::EkfStateVector(state_vector) => (
                RecoControlMessage::EkfStateVector {
                    target,
                    vector: state_vector,
                },
                "RecoEkfStateVector",
            ),
            SharedRecoCommand::InitialCovarianceMatrix(initial_covariance_matrix) => (
                RecoControlMessage::InitialCovarianceMatrix {
                    target,
                    matrix: initial_covariance_matrix,
                },
                "RecoInitialCovarianceMatrix",
            ),
            SharedRecoCommand::TimerValues(timer_values) => (
                RecoControlMessage::TimerValues {
                    target,
                    values: timer_values,
                },
                "RecoTimerValues",
            ),
            SharedRecoCommand::AltimeterOffsets(altimeter_offsets) => (
                RecoControlMessage::AltimeterOffsets {
                    target,
                    offsets: altimeter_offsets,
                },
                "RecoAltimeterOffsets",
            ),
        };

        self.enqueue_reco_command(gps_handle, reco_command, label);
    }

    /// Processes a RECO command sent from a sequence.
    fn handle_sequence_reco_message(
        &self,
        gps_handle: Option<&GpsHandle>,
        command: RecoSequenceCommand,
    ) {
        let (reco_command, label) = match command {
            RecoSequenceCommand::Launch => (RecoControlMessage::Launch, "RecoLaunch"),
            RecoSequenceCommand::InitEKF => (RecoControlMessage::InitEKF, "RecoInitEKF"),
        };

        self.enqueue_reco_command(gps_handle, reco_command, label);
    }

    pub(crate) fn create_abort_stage(
        &mut self,
        mappings: &Mappings,
        abort_stages: &mut AbortStages,
        stage_config: AbortStageConfig,
    ) {
        let mut valve_lookup: HashMap<String, (&str, u32, bool)> = HashMap::new();
        for mapping in mappings {
            if mapping.sensor_type == SensorType::Valve {
                let normally_closed = mapping.normally_closed.unwrap_or(true);
                valve_lookup.insert(
                    mapping.text_id.clone(),
                    (&mapping.board_id, mapping.channel, normally_closed),
                );
            }
        }

        // stores [sam_board_id, (channel_num, powered, timer)]. every valve that an
        // operator set an abort config for
        let mut board_valves: HashMap<String, Vec<ValveAction>> = HashMap::new();
        for (valve_name, valve_state_info) in stage_config.valve_safe_states {
            // get the mapping for the current valve
            let Some(&(board_id, channel, normally_closed)) = valve_lookup.get(&valve_name) else {
                eprintln!(
                    "Abort valve '{}' not found in mappings. Skipping command.",
                    valve_name
                );
                continue;
            };

            // determine if we want to give power to this valve
            let closed = valve_state_info.desired_state == ValveState::Closed;
            let powered = closed != normally_closed;

            // append our determination of whether to power this valve to its SAM
            // board vector
            board_valves
                .entry(board_id.to_string())
                .or_default()
                .push(ValveAction {
                    channel_num: channel,
                    powered,
                    timer: Duration::from_millis(valve_state_info.safing_timer as u64),
                });
        }

        // remove this stage if it existed previously
        if let Some(stage) = abort_stages
            .iter()
            .position(|s| s.name == stage_config.stage_name)
        {
            abort_stages.swap_remove(stage);
        }

        // add to global abort_stages
        abort_stages.push(AbortStage {
            name: stage_config.stage_name,
            abort_condition: stage_config.abort_condition,
            aborted: false,
            valve_safe_states: board_valves,
        });
    }

    pub(crate) fn handle_setting_abort_stage(
        &mut self,
        socket: &UdpSocket,
        stage_name: String,
        abort_stages: &mut AbortStages,
    ) {
        // change the abort stage in vehicle state by looking through saved abort
        // stage configs. if name doesn't match up throw an error
        if let Some(stage) = abort_stages.iter().find(|m| m.name == stage_name) {
            self.set_abort_stage(stage);
        } else {
            eprintln!("Tried to set abort stage to {stage_name} but could not find the stage.");
            return;
        }

        self.send_sams_abort_stage(socket, &None);
    }

    // sends all sams the current abort stage's safe valve states. if "None"
    // board_id is passed, message is sent to all sams. else, a message is sent
    // to the board id passed in (if it is valid)
    pub(crate) fn send_sams_abort_stage(&self, socket: &UdpSocket, board_id: &Option<&String>) {
        // send sams the safe states that their valves should be in.
        // if a channel is not specified, it means we want that valve to just stay
        // in whatever state they are in already

        // individual board
        if board_id.is_some() {
            if let Some(device) = self.devices.iter().find(|d| {
                d.get_board_id().deref() == board_id.unwrap()
                    && board_id.unwrap().starts_with("sam")
            }) {
                if let Some(valve_states_to_send) = self
                    .state
                    .abort_stage
                    .valve_safe_states
                    .get(device.get_board_id())
                {
                    let command = SamControlMessage::AbortStageValveStates {
                        valve_states: valve_states_to_send.clone(),
                    };

                    // send message to this sam board
                    if let Err(msg) = self.serialize_and_send(socket, board_id.unwrap(), &command) {
                        println!("{}", msg);
                    } else {
                        println!(
                            "Sent {} abort stage's valve safe states to SAM: {}",
                            self.state.abort_stage.name,
                            board_id.unwrap()
                        );
                    }
                } else {
                    println!(
                        "No abort stage configuration to send to {}",
                        device.get_board_id()
                    );
                }
            } else {
                eprintln!("Invalid board id passed in when trying to send sams abort stage: Either your board does not exist or is not a sam.");
            }
        } else {
            for (board_id, valves) in self.state.abort_stage.valve_safe_states.iter() {
                // create message for this sam board
                let command = SamControlMessage::AbortStageValveStates {
                    valve_states: valves.clone(),
                };

                // send message to this sam board
                if let Err(msg) = self.serialize_and_send(socket, board_id, &command) {
                    println!("{}", msg);
                } else {
                    println!(
                        "Sent {} abort stage's valve safe states to SAM: {}",
                        self.state.abort_stage.name, board_id
                    );
                }
            }
        }
    }

    /// Clears the abort status from all sams. This is used to tell a SAM that
    /// we are no longer in an abort state, which allows for future aborts to be
    /// performed.
    pub(crate) fn send_sams_clear_abort_status(&mut self, socket: &UdpSocket) {
        for device in self.devices.iter() {
            if device.get_board_id().starts_with("sam") {
                let command = SamControlMessage::ClearAbortStatus;
                if let Err(msg) = self.serialize_and_send(socket, device.get_board_id(), &command) {
                    println!("{}", msg);
                } else {
                    println!("Cleared abort status from {}", device.get_board_id());
                }
            }
        }

        // clear aborted state for this abort stage
        self.state.abort_stage.aborted = false;
    }

    pub(crate) fn send_sams_abort(&mut self, socket: &UdpSocket, sequences: &mut Sequences) {
        // kill all sequences besides the abort stage sequence
        for (name, sequence) in &mut *sequences {
            if name != "AbortStage" {
                if let Err(e) = sequence.kill() {
                    println!("Couldn't kill a sequence in preperation for abort, continuing normally: {e}");
                }
            }
        }

        // send message to sams
        for device in self.devices.iter() {
            if device.get_board_id().starts_with("sam") {
                let command = SamControlMessage::Abort;
                // send message to this sam board
                if let Err(msg) = self.serialize_and_send(socket, device.get_board_id(), &command) {
                    println!("{}", msg);
                } else {
                    println!(
                        "Sent abort message to SAM: {}, which will use {} stage's safe valves.",
                        device.get_board_id(),
                        self.state.abort_stage.name
                    );
                }
            }
        }

        // update state to say that we have aborted in this stage
        self.state.abort_stage.aborted = true;
    }

    // Clears any stored abort stages on sams
    pub(crate) fn send_sam_clear_abort_stage(&mut self, socket: &UdpSocket) {
        for device in self.devices.iter() {
            if device.get_board_id().starts_with("sam") {
                let command = SamControlMessage::ClearStoredAbortStage {};
                if let Err(msg) = self.serialize_and_send(socket, device.get_board_id(), &command) {
                    println!("{}", msg);
                } else {
                    println!("Cleared abort stage from {} memory", device.get_board_id());
                }
            }
        }
    }

    pub(crate) fn send_sams_toggle_camera(&self, socket: &UdpSocket, should_enable: bool) {
        for device in self.devices.iter() {
            // only send camera enable message to flight sams
            if device.get_board_id().starts_with("sam-2")
                || device.get_board_id().starts_with("sam-3")
            {
                // create message for this sam board
                let command = SamControlMessage::CameraEnable(should_enable);

                // send message to this sam board
                if let Err(msg) = self.serialize_and_send(socket, device.get_board_id(), &command) {
                    println!("{}", msg);
                }
            }
        }
    }

    pub(crate) fn send_sams_toggle_launch_lug_arm(
        &self,
        socket: &UdpSocket,
        sam_hostname: String,
        should_enable: bool,
    ) {
        if let Some(device) = self
            .devices
            .iter()
            .find(|d| d.get_board_id() == &sam_hostname)
        {
            let command = SamControlMessage::LaunchLugArm(should_enable);

            // send message to this sam board
            if let Err(msg) = self.serialize_and_send(socket, device.get_board_id(), &command) {
                println!("{}", msg);
            }
        } else {
            eprintln!("Invalid board id passed in when trying to send sams launch lug arm: Either your board does not exist or is not a sam.");
        }
    }

    pub(crate) fn send_sams_toggle_launch_lug_detonate(
        &self,
        socket: &UdpSocket,
        sam_hostname: String,
        should_enable: bool,
    ) {
        if let Some(device) = self
            .devices
            .iter()
            .find(|d| d.get_board_id() == &sam_hostname)
        {
            let command = SamControlMessage::LaunchLugDetonate(should_enable);

            // send message to this sam board
            if let Err(msg) = self.serialize_and_send(socket, device.get_board_id(), &command) {
                println!("{}", msg);
            }
        } else {
            eprintln!("Invalid board id passed in when trying to send sams launch lug detonate: Either your board does not exist or is not a sam.");
        }
    }

    pub(crate) fn send_bms_command(&self, socket: &UdpSocket, command: bms::Command) {
        let Some(bms) = self.devices.iter().find(|d| d.id.starts_with("bms")) else {
            println!("Couldn't send a BMS command as BMS isn't connected.");
            return;
        };

        if let Err(msg) = self.serialize_and_send(socket, &bms.id, &command) {
            println!("{}", msg);
        }
    }

    /// Update GPS-related fields on the vehicle state with a new sample.
    pub(crate) fn update_gps(&mut self, sample: GpsState) {
        self.state.gps = Some(sample);
        self.state.gps_valid = true;
    }

    /// Mark GPS data as invalid for the current control-loop iteration.
    ///
    /// The underlying GPS values are preserved for debugging/logging, but
    /// downstream code should treat them as stale once this flag is false.
    pub(crate) fn invalidate_gps(&mut self) {
        self.state.gps_valid = false;
    }

    /// Update RECO-related fields on the vehicle state with new samples from
    /// all three MCUs. The array should contain: [MCU A (spidev1.2), MCU B
    /// (spidev1.1), MCU C (spidev1.0)]
    pub(crate) fn update_reco(&mut self, samples: [Option<RecoState>; 3]) {
        self.state.rbf.reco = get_reco_rbf_values(&samples);
        self.state.reco = samples.into();
        self.state.reco_valid = true;
    }

    /// Mark RECO data as invalid for the current control-loop iteration.
    ///
    /// The underlying RECO values are preserved for debugging/logging, but
    /// downstream code should treat them as stale once this flag is false.
    pub(crate) fn invalidate_reco(&mut self) {
        self.state.reco_valid = false;
    }

    pub(crate) fn get_state(&self) -> &VehicleState {
        &self.state
    }

    /// Returns whether the FC should monitor servo disconnects.
    pub(crate) fn servo_disconnect_abort_enabled(&self) -> bool {
        self.servo_disconnect_abort_enabled
    }

    /// Returns whether the FC is still actively communicating with servo
    /// (pulling data and pushing telemetry).
    pub(crate) fn servo_communication_enabled(&self) -> bool {
        self.servo_communication_enabled
    }

    /// Sets whether the FC should continue communicating with servo.
    pub(crate) fn set_servo_communication_enabled(&mut self, enabled: bool) {
        self.servo_communication_enabled = enabled;
    }

    pub(crate) fn set_abort_stage(&mut self, stage: &AbortStage) {
        self.state.abort_stage = stage.clone();
    }

    pub(crate) fn iter_mut(&mut self) -> ::core::slice::IterMut<'_, Device> {
        self.devices.iter_mut()
    }

    pub(crate) fn iter(&self) -> ::core::slice::Iter<'_, Device> {
        self.devices.iter()
    }
}

/// Gets the RBF values for each RECO MCU from the RECO state samples.
pub(crate) fn get_reco_rbf_values(samples: &[Option<RecoState>; 3]) -> [u8; 3] {
    [
        samples[0]
            .as_ref()
            .map(|s| u8::from(s.rbf_enabled))
            .unwrap_or(0),
        samples[1]
            .as_ref()
            .map(|s| u8::from(s.rbf_enabled))
            .unwrap_or(0),
        samples[2]
            .as_ref()
            .map(|s| u8::from(s.rbf_enabled))
            .unwrap_or(0),
    ]
}

/// Passes a CTV command to the engine controller link. Control vectors go
/// through the placeholder allocation first; see `ctv_allocation`.
fn handle_ctv_message(ec_link: Option<&EcLinkHandle>, message: CtvControlMessage, gnc_owns_ec: bool) {
    let Some(link) = ec_link else {
        eprintln!("CTV command {message:?} dropped: the EC link isn't running.");
        return;
    };

    if !ctv_command_allowed(&message, gnc_owns_ec) {
        eprintln!("CTV command {message:?} refused: the flight logic is commanding the EC.");
        return;
    }

    let demand = match message {
        CtvControlMessage::Control(control) => Allocation::PLACEHOLDER.demand(&control),
        CtvControlMessage::Actuators(demand) => demand,
        CtvControlMessage::Arm => return request_ctv(link, Request::Arm),
        CtvControlMessage::Disarm => return request_ctv(link, Request::Disarm),
        CtvControlMessage::Terminate => return request_ctv(link, Request::Terminate),
        CtvControlMessage::ClearSafing => return request_ctv(link, Request::ClearSafing),
    };

    if let Err(reason) = link.set_demand(&demand) {
        eprintln!("CTV demand {demand:?} not sent: {reason:?}");
    }
}

/// Guidance owns actuator demands and the normal disarm while it is flying.
/// An explicit terminate is always available.
pub(crate) fn ctv_command_allowed(message: &CtvControlMessage, gnc_owns_ec: bool) -> bool {
    !gnc_owns_ec
        || !matches!(
            message,
            CtvControlMessage::Control(_)
                | CtvControlMessage::Actuators(_)
                | CtvControlMessage::Disarm
        )
}

fn request_ctv(link: &EcLinkHandle, request: Request) {
    if let Err(e) = link.request(request) {
        eprintln!("CTV {request:?} not sent: {e}");
    }
}

/// performs a flight handshake with the board.
pub(crate) fn handshake(address: &SocketAddr, socket: &UdpSocket) -> Result<()> {
    let mut buf: [u8; 1024] = [0; 1024];
    let serialized = postcard::to_slice(&DataMessage::Identity("flight-01".to_string()), &mut buf)
        .map_err(Error::SerializationFailed)?;
    socket
        .send_to(serialized, address)
        .map_err(Error::TransportFailed)?;
    Ok(())
}

/// Gets the most recent UDP Commands
pub(crate) fn receive(socket: &UdpSocket) -> Vec<(SocketAddr, DataMessage<'static>)> {
    let mut messages = Vec::new();
    let mut buf: [u8; 1024] = [0; 1024];

    loop {
        let (size, address) = match socket.recv_from(&mut buf) {
            Ok(metadata) => metadata,
            Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(e) => {
                eprintln!("Can't get receive incoming ethernet packets: {e:#?}");
                break;
            }
        };

        let serialized_message = match postcard::from_bytes::<DataMessage>(&buf[..size]) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("Received a message from a board, but couldn't decode it, packet was of size {}: {e}", size);
                continue;
            }
        };

        messages.push((address, serialized_message));
    }

    messages
}

type Result<T> = ::std::result::Result<T, Error>;
pub(crate) enum Error {
    SerializationFailed(postcard::Error),
    TransportFailed(io::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::SerializationFailed(e) => {
                write!(f, "Couldn't serialize an outgoing message: {e}")
            }
            Self::TransportFailed(e) => {
                write!(f, "Couldn't send data to a device: {e}")
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adc_only_update_preserves_last_imu_reading() {
        let mut devices = Devices::new();
        let mappings = Mappings::new();
        let imu = fc_sensors::Imu {
            accelerometer: fc_sensors::Vector {
                z: 9.8,
                ..Default::default()
            },
            ..Default::default()
        };
        devices.update_fc_imu_adc(
            &ImuAdcSample {
                imu: Some(imu),
                imu_read_at: std::time::Instant::now(),
                adc: fc_sensors::AdcData::default(),
            },
            &mappings,
        );

        let adc = fc_sensors::AdcData {
            current_loop_pt: 1.0,
            ..Default::default()
        };
        let sample = ImuAdcSample {
            imu: None,
            imu_read_at: std::time::Instant::now(),
            adc,
        };
        devices.update_fc_imu_adc(&sample, &mappings);

        assert_eq!(devices.state.fc_sensors.imu, imu);
        assert_eq!(devices.state.fc_sensors.adc, adc);
    }

    #[test]
    fn disarm_is_ground_only_but_terminate_is_always_available() {
        assert!(ctv_command_allowed(&CtvControlMessage::Disarm, false));
        assert!(!ctv_command_allowed(&CtvControlMessage::Disarm, true));
        assert!(ctv_command_allowed(&CtvControlMessage::Terminate, true));
    }
}
