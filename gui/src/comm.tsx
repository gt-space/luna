import { emit, listen } from "@tauri-apps/api/event";
import { invoke } from "@tauri-apps/api/tauri";
import { createSignal } from "solid-js";
import { ACTIVITY_WARN_THRESH, DISCONNECT_ACTIVITY_THRESH, SERVER_PORT } from "./appdata";
import { appWindow } from '@tauri-apps/api/window';
import { Buffer } from 'buffer';
import { abort } from "process";

// signals work well for updating state in the same window
export const [sessionId, setSessionId] = createSignal();
export const [serverIp, setServerIp] = createSignal();
export const [selfIp, setSelfIp] = createSignal();
export const [selfPort, setSelfPort] = createSignal();
// default to umbilical source
export const [currentDataSource, setCurrentDataSource] = createSignal<TelemetrySource>("umbilical");
export const [isConnected, setIsConnected] = createSignal(false);
export const [activity, setActivity] = createSignal(0);
export const [alerts, setAlerts] = createSignal();
export const [forwardingId, setForwardingId] = createSignal();

const[activityExceeded, setActivityExceeded] = createSignal(false);
const[prevConnected, setprevConnected] = createSignal(false);
const[forwardingExpiration, setForwardingExpiration] = createSignal(540);
var firstTime = true;
let activeStreamSocket: WebSocket | null = null;
let reconnectingStream = false;

export type TelemetrySource = 'umbilical' | 'tel';

interface OpenStreamRequest {
  ip: string,
  source: TelemetrySource,
}

// a State object can be passed as a payload for tauri events for state management across windows
export interface State {
  selfIp: string,
  selfPort: number,
  sessionId: string,
  forwardingId: string,
  currentDataSource: TelemetrySource,
  serverIp: string,
  isConnected: boolean,
  alerts: Array<Alert>,
  feedsystem: string,
  configs: Array<Config>,
  activeConfig: string,
  sequences: Array<Sequence>,
  calibrations: Map<string, number>,
  abortStages: Array<AbortStage>,
  activeAbortStage: string
}

// interface for the server's authentication response
export interface AuthResponse {
  is_admin: boolean,
  session_id: string,
}

// interface for the server's response to start forwarding
export interface PortResponse {
  target_id: string,
  seconds_to_expiration: number,
}

// interface to represent mappings
export interface Mapping {
  text_id: string,
  board_id: string,
  sensor_type: string,
  channel: number,
  computer: string,
  min: number,
  max: number,
  powered_threshold: number,
  normally_closed: any
}

// interface to represent Configurations
export interface Config {
  id: string,
  mappings: Mapping[]
}

// interface to represent a Sequence
export interface Sequence {
  name: string,
  configuration_id: string,
  script: string
}

export interface Trigger {
  name: string,
  condition: string,
  active: boolean,
  script: string
}

// interface representing the 'state' from the input stream
export interface StreamState {
  valve_states: object,
  sensor_readings: Record<string, StreamSensor>,
  rolling: object,
  update_times: object,
  sequences_running: Array<string>,
  bms: BMS,
  fc_sensors: FCSensors,
  reco: [RECO | undefined, RECO | undefined, RECO | undefined],
  gps: GPS | undefined,
  rbf: RBFState,
  abort_stage: object,
  /** CTV flight logic status; absent when servo or the flight computer predates it */
  ctv?: CtvStatus
}

// mirrors common::comm::ctv::CtvMode
export type CtvMode = 'Off' | 'Idle' | 'Armed' | 'Flight' | 'AbortLand' | 'Landed' | 'Safed';

// mirrors common::comm::ctv::CtvCheck
export interface CtvCheck {
  name: string,
  ok: boolean,
  detail: string,
}

// mirrors common::comm::ctv::CtvNav
export interface CtvNav {
  /** "Healthy", "Leveling", "Unhealthy(...)", "Failed(...)" */
  health: string,
  /** the uncertainties are valid: the filter has produced an estimate */
  has_estimate: boolean,
  /** 1 sigma, m, north / east / down */
  position_std_m: number[],
  /** 1 sigma, m/s, north / east / down */
  velocity_std_mps: number[],
  tilt_std_deg: number,
  heading_std_deg: number,
  /** barometer, GPS, magnetometer, LiDAR 1 to 4: 1 taken, 0 rejected, -1 none yet */
  sensor_results: number[],
  /** there has been a GPS update, so gps_nis is valid */
  has_gps_nis: boolean,
  gps_nis: number,
}

// mirrors common::comm::ctv::CtvSample: one control period
export interface CtvSample {
  /** which groups of values are valid: 1 the estimate, 2 the controller's input and the schedule, 4 the command */
  available: number,
  /** the flight computer's clock, s */
  time_s: number,
  mission_s: number,
  /** the estimate, navigation frame (NED from the filter's origin) */
  position_ned_m: number[],
  velocity_ned_mps: number[],
  body_rate_dps: number[],
  tilt_deg: number,
  /** what the controller was given and what the schedule asked, pad frame: north, east, up */
  pad_position_m: number[],
  pad_velocity_mps: number[],
  reference_position_m: number[],
  reference_velocity_mps: number[],
  /** thrust N, TVC pitch deg, TVC yaw deg, roll torque N m */
  command: number[],
}

// mirrors common::comm::ctv::CtvGainSet: one gain schedule (hop) the flight computer can fly
export interface CtvGainSet {
  /** "1m" for hops/1m/gains */
  name: string,
  apex_m: number,
  schedule_end_s: number,
  /** identity of the verified gain tables */
  gains: string,
}

// mirrors common::comm::ctv::CtvStatus
export interface CtvStatus {
  mode: CtvMode,
  mission_time_s: number,
  schedule_time_s: number,
  schedule_end_s: number,
  altitude_m: number,
  tilt_deg: number,
  speed_mps: number,
  ec_connected: boolean,
  /** "Disarmed", "Armed", "Safing", or empty if unknown */
  ec_state: string,
  ec_safing_reason: string,
  fault: string,
  last_event: string,
  gains: string,
  /** absent from a flight computer that predates hop selection */
  gain_sets?: CtvGainSet[],
  /** index in gain_sets of the schedule a start flies */
  gain_set?: number,
  missed_ticks: number,
  preflight: CtvCheck[],
  can_start: boolean,
  /** absent from a flight computer that predates the plots */
  nav?: CtvNav,
  tvc_limit_deg?: number,
  /** the control periods since the previous status */
  samples?: CtvSample[],
}

// mirrors common::comm::ctv::CtvOperatorCommand (serde snake_case)
export type CtvOperatorCommand =
  | 'arm_ec'
  | 'disarm_ec'
  | 'start_flight'
  | 'abort_land'
  | 'terminate'
  | 'clear_safing'
  | 'reinit_nav';

// interface to represent the transport stats we can get for one telemetry source
export interface TelemetrySourceStats {
  time_since_update_ms: number | null,
  update_rate_hz: number | null,
  packet_size_bytes: number | null,
}

// interface to represent the transport stats for all telemetry sources
export interface TelemetryStatsResponse {
  umbilical: TelemetrySourceStats,
  tel: TelemetrySourceStats,
}

// interface to represent the RBF state
export interface RBFState {
  bms: number,
  reco: [number, number, number],
  sam: Record<string, number>,
}

// interface to represent a sensor from stream data
export interface StreamSensor {
  value: number,
  unit: string,
  quality: string,
  raw_count?: number | null
}

// interface to represent bus data (voltage + current)
export interface Bus {
  voltage: number,
  current: number
}

// interface to represent BMS data
export interface BMS {
  battery_bus: Bus,
  umbilical_bus: Bus,
  sam_power_bus: Bus,
  ethernet_bus: Bus,
  tel_bus: Bus,
  fcb_bus: Bus,
  five_volt_rail: Bus,
  charger: number,
  chassis: number,
  e_stop: number,
  rbf_tag: number,
  reco_load_switch_1: number,
  reco_load_switch_2: number,
}

export interface Vector {
  x: number,
  y: number,
  z: number
}

// interface to represent IMU data (accelerometer + gyroscope)
export interface IMU {
  accelerometer: Vector,
  gyroscope: Vector
}

export interface FCAdcData {
  rail_3v3: Bus,
  rail_5v: Bus,
  current_loop_pt: number,
}

// interface to represent fc sensors data
export interface FCSensors {
  imu: IMU,
  adc: FCAdcData,
  magnetometer: Vector,
  barometer: {
    pressure: number,
    temperature: number,
  },
}

// interface to represent RECO data for one MCU
export interface RECO {
  /** Quaternion representing vehicle attitude [w, x, y, z] */
  quaternion: [number, number, number, number],
  /** Position [longitude, latitude, altitude] in degrees and meters */
  lla_pos: [number, number, number],
  /** Velocity of vehicle [north, east, down] in m/s */
  velocity: [number, number, number],
  /** Gyroscope bias offset [x, y, z] */
  g_bias: [number, number, number],
  /** Accelerometer bias offset [x, y, z] */
  a_bias: [number, number, number],
  /** Gyro scale factor [x, y, z] */
  g_sf: [number, number, number],
  /** Acceleration scale factor [x, y, z] */
  a_sf: [number, number, number],
  /** Linear acceleration [x, y, z] in m/s² */
  lin_accel: [number, number, number],
  /** Angular rates (pitch, yaw, roll) in rad/s */
  angular_rate: [number, number, number],
  /** Magnetometer data [x, y, z] */
  mag_data: [number, number, number],
  /** Temperature in Kelvin */
  temperature: number,
  /** Pressure in Pa */
  pressure: number,
  /** Channel 1 Driver 1 voltage */
  vref_ch1_dr1: number,
  /** Channel 1 Driver 2 voltage */
  vref_ch1_dr2: number,
  /** Channel 2 Driver 1 voltage */
  vref_ch2_dr1: number,
  /** Channel 2 Driver 2 voltage */
  vref_ch2_dr2: number,
  /** Recovery Driver 1 current */
  sns1_current: number,
  /** Recovery Driver 2 current */
  sns2_current: number,
  /** 24V rail voltage */
  v_rail_24v: number,
  /** 3.3V rail voltage */
  v_rail_3v3: number,
  /** Barometer value from fading memory filter */
  fading_memory_baro: number,
  /** GPS value from fading memory filter */
  fading_memory_gps: number,
  /** Stage 1 enabled flag */
  stage1_enabled: boolean,
  /** Stage 2 enabled flag */
  stage2_enabled: boolean,
  /** RECO recvd launch flag */
  reco_recvd_launch: boolean,
  /** Fault status bytes for RECO drivers/channels */
  reco_driver_faults: number[],
  /** EKF has blown up flag */
  ekf_blown_up: boolean,
  /** Use timer instead of EKF for drogue */
  drouge_timer_enable: boolean,
  /** Use timer instead of altimeter for main */
  main_timer_enable: boolean,
  /** Whether RBF is installed */
  rbf_enabled: boolean,
}

export interface RecoProcessNoiseMatrix {
  nu_gv_mat: number[],
  nu_gu_mat: number[],
  nu_av_mat: number[],
  nu_au_mat: number[],
}

export interface RecoMeasurementNoiseMatrix {
  gps_noise_matrix: number[],
  barometer_noise: number,
}

export interface RecoEkfStateVector {
  quaternion: number[],
  lla_pos: number[],
  velocity: number[],
  g_bias: number[],
  a_bias: number[],
  g_sf: number[],
  a_sf: number[],
}

export interface RecoInitialCovarianceMatrix {
  att_unc0: number[],
  pos_unc0: number[],
  vel_unc0: number[],
  gbias_unc0: number[],
  abias_unc0: number[],
  gsf_unc0: number[],
  asf_unc0: number[],
}

export interface RecoTimerValues {
  drouge_timer: number,
  main_timer: number,
  drouge_timer_enable: number,
  main_timer_enable: number,
}

export interface RecoAltimeterOffsets {
  ekf_lockout_time: number,
  h_offset_alt: number,
  h_offset_filter: number,
  flight_baro_fmf_parameter: number,
  ground_baro_fmf_parameter: number,
  flight_gps_fmf_parameter: number,
  ground_gps_fmf_parameter: number,
}

export type RecoGuiTarget = "all" | "a" | "b" | "c";

type RecoGuiCommandPayload =
  | { message_type: "process_noise_matrix"; payload: RecoProcessNoiseMatrix }
  | { message_type: "measurement_noise_matrix"; payload: RecoMeasurementNoiseMatrix }
  | { message_type: "ekf_state_vector"; payload: RecoEkfStateVector }
  | { message_type: "initial_covariance_matrix"; payload: RecoInitialCovarianceMatrix }
  | { message_type: "timer_values"; payload: RecoTimerValues }
  | { message_type: "altimeter_offsets"; payload: RecoAltimeterOffsets };

export type RecoGuiCommandRequest = { target: RecoGuiTarget } & RecoGuiCommandPayload;

// interface to represent GPS data
export interface GPS {
  latitude_deg: number,
  longitude_deg: number,
  altitude_m: number,
  north_mps: number,
  east_mps: number,
  down_mps: number,
  timestamp_unix_ms: number | null,
  has_fix: boolean,
  num_satellites: number,
}

// Alert object
export interface Alert {
  time: string,
  agent: string,
  message: string,
}

// interface to represent mappings
export interface AbortStageMapping {
  valve_name: string,
  abort_stage: any,
  timer_to_abort: number
}

// interface to represent Configurations
export interface AbortStage {
  id: string,
  abort_condition: string,
  mappings: AbortStageMapping[]
}

// Agent enum
export enum Agent {
  GUI = 'GUI',
  SERVO = 'SERVO',
  FC = 'FC',
}

// on load initialize state and set local signals
console.log('loaded - comm');
invoke('initialize-state', {window: appWindow});
listen('state', (event) => {
  setServerIp((event.payload as State).serverIp);
  setIsConnected((event.payload as State).isConnected);
  setSessionId((event.payload as State).sessionId);
  setForwardingId((event.payload as State).forwardingId);
  setSelfIp((event.payload as State).selfIp);
  setSelfPort((event.payload as State).selfPort);
  setCurrentDataSource((event.payload as State).currentDataSource);
});

// clock for activity
setInterval(() =>{
  setActivity(activity() as number + 10);
  if (document.getElementById('activity') != null) {
    document.getElementById('activity')!.style.color = activity() < ACTIVITY_WARN_THRESH? '#1DB55A':'#C53434';
  }
  if (document.getElementById('status') != null) {
    document.getElementById('status')!.style.color = isConnected()? '#1DB55A':'#C53434';
  }
}, 10);


// regex expression to validate ip address
const ipRegExp = /^(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)\.(25[0-5]|2[0-4][0-9]|[01]?[0-9][0-9]?)$/;

// list of hosts to check when connecting
const hostsToCheck = ['127.0.0.1', 'server-01.local', 'server-02.local', '192.168.1.10']

// wrapper function to connect to the server
export async function connect(ip: string) {

  if (ip.length != 0) {
    const response = await getConfigs(ip);
    if (response instanceof Error) {
      return 'Could not connect';
    } else {
      return await afterConnect(ip);
    }
  } else {
    for (var i = 0; i < hostsToCheck.length; i++) {
      const response = await getConfigs(hostsToCheck[i]);
      console.log('response', response);
      if (!(response instanceof Error) || response instanceof SyntaxError) {
        return await afterConnect(hostsToCheck[i]);
      }
    }
  }
}

// function to set up state after connect
export async function afterConnect(ip:string) {
  console.log('after connect!');
  var result = 'Invalid IP';
  const isIpValid = true;
  if (isIpValid) {
    emit('activity', 0);
    setprevConnected(true);
    //update state
    await invoke('update_session_id', {window: appWindow, value: /*(status as AuthResponse).session_id}*/ "session_id not in use"});
    await invoke('update_forwarding_id', {window: appWindow, value: "forwarding_id not in use"});
    await invoke('update_is_connected', {window: appWindow, value: true});
    await invoke('update_server_ip', {window: appWindow, value: ip});
    invoke('add_alert', {window: appWindow,
      value: {time: (new Date()).toLocaleTimeString(), agent: Agent.GUI.toString(), message: "Connected to Servo"} as Alert
    })
    result = '';
    var configs = await getConfigs(ip);
    var configMap = new Map(Object.entries(configs));
    var configArray = Array.from(configMap, ([name, value]) => ({'id': name, 'mappings': value }));
    invoke('update_configs', {window: appWindow, value: configArray});
    var abortStages = await getAbortStages(ip);
    const stages = (abortStages as { stages: Array<{ stage_name: string, abort_condition: string, valve_safe_states: Record<string, { desired_state: string, safing_timer: number }> }> }).stages;
    const abortStageArray = stages.map(stage => {
      const mappings: AbortStageMapping[] = Object.entries(stage.valve_safe_states).map(([valve_name, valveState]) => ({
        valve_name: valve_name,
        abort_stage: valveState.desired_state,
        timer_to_abort: valveState.safing_timer
      }));
      return {
        id: stage.stage_name,
        abort_condition: stage.abort_condition,
        mappings: mappings
      } as AbortStage;
    });
    invoke('update_abort_stages', {window: appWindow, value: abortStageArray});
    const sequences = await getSequences(ip);
    const sequenceMap = sequences as object;
    const sequenceArray = sequenceMap['sequences' as keyof typeof sequenceMap];
    invoke('update_sequences', {window: appWindow, value: sequenceArray});
    emit('open_stream', {
      ip,
      source: currentDataSource(),
    } as OpenStreamRequest);
  }
  return result;
}

export function telemetrySourceLabel(source: TelemetrySource) {
  return source === 'umbilical' ? 'Umbilical' : 'Radio';
}

export async function selectTelemetrySource(source: TelemetrySource) {
  await invoke('update_current_data_source', {window: appWindow, value: source});

  if (isConnected() && serverIp()) {
    emit('open_stream', {
      ip: serverIp() as string,
      source,
    } as OpenStreamRequest);
  }
}

// function to receive configurations from server
export async function getConfigs(ip: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/mappings`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
    });
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to send the currently active config to server
export async function sendActiveConfig(ip: string, config: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/active-configuration`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({'configuration_id': config}),
    });
    console.log('sent active config to server');
    // send camera enable sequence
    sendSequence(ip, "CameraEnable", Buffer.from("sam_camera_toggle(True)\n").toString('base64'), config);
    // send camera disable sequence
    sendSequence(ip, "CameraDisable", Buffer.from("sam_camera_toggle(False)\n").toString('base64'), config);
    console.log('sent camera enable and disable sequences to server');
    return await response.json();
  } catch(e) {
    return e;
  }
}

// sends a new or updated config to server
export async function sendConfig(ip: string, config: Config): Promise<Response> {
  const regex = /"(-|)([0-9]+(?:\.[0-9]+)?)"/g ;
  //console.log(JSON.stringify({'configuration_id': config.id, 'mappings': config.mappings}).replace(regex, '$1$2').replace("NaN", "null"))
  const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/mappings`, {
    headers: new Headers({ 'Content-Type': 'application/json'}),
    method: 'POST',
    body: JSON.stringify({'configuration_id': config.id, 'mappings': config.mappings}).replace(regex, '$1$2').replace("NaN", "null"),
  });
  console.log('sent config to server:', JSON.stringify({'configuration_id': config.id, 'mappings': config.mappings}).replace(regex, '$1$2'));
  return response;
}

// deletes a config from the server
export async function deleteConfig(ip: string, configId: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/mappings`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'DELETE',
      body: JSON.stringify({'configuration_id': configId}),
    });
    console.log('deleted config from server');
    return response;
  } catch (e) {
    return e;
  }
}

// function to receive abort stages from server
export async function getAbortStages(ip: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/abort-config`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
    });
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to send the currently active abort stage to server
export async function sendActiveAbortStage(ip: string, abortStage: string) {
  // try {
  //   const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/active-abort-stage`, {
  //     headers: new Headers({ 'Content-Type': 'application/json'}),
  //     method: 'POST',
  //     body: JSON.stringify({'stage_name': abortStage}),
  //   });
  //   console.log('sent active abort stage to server');
  //   return await response.json();
  // } catch(e) {
  //   return e;
  // }
  return Promise.resolve(new Response().json());
}

// sends a new or updated abort stage to server
export async function sendAbortStage(ip: string, abortStage: AbortStage): Promise<Response> {
  const regex = /"(-|)([0-9]+(?:\.[0-9]+)?)"/g ;

  // transforms mappings into valve_safe_states hashmap
  const valveSafeStates: Record<string, { desired_state: string, safing_timer: number }> = {};
  for (const mapping of abortStage.mappings) {
    if (mapping.valve_name && mapping.abort_stage !== null && !isNaN(mapping.timer_to_abort)) {
      valveSafeStates[mapping.valve_name] = {
        desired_state: mapping.abort_stage, // "open" or "closed"
        safing_timer: mapping.timer_to_abort
      };
    }
  }

  const requestBody = {
    stage_name: abortStage.id,
    abort_condition: abortStage.abort_condition,
    valve_safe_states: valveSafeStates
  };

  const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/abort-config`, {
    headers: new Headers({ 'Content-Type': 'application/json'}),
    method: 'PUT',
    body: JSON.stringify(requestBody).replace(regex, '$1$2').replace("NaN", "null"),
  });
  console.log('sent abort stage to server:', JSON.stringify(requestBody).replace(regex, '$1$2'));
  return response;
}

// deletes an abort stage from the server
export async function deleteAbortStage(ip: string, abortStageId: string): Promise<Response> {
  try {
    console.log('abortStageId:', abortStageId);
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/abort-config`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'DELETE',
      body: JSON.stringify({'name': abortStageId}),
    });
    console.log('deleted abort stage from server');
    return response;
  } catch (e) {
    console.log('error deleting abort stage:', e);
    throw e;
  }
}

// function to run an abort stage
export async function runAbortStage(ip: string, name: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/set-stage`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'PUT',
      body: JSON.stringify({'stage_name': name}),
    });
    console.log('sent abort stage to server to run');

    if (!response.ok) {
      console.log("http fail");
      return { success: false, error: `HTTP ${response.status}`, body: await response.text() };
    }

    console.log("success");

    return { success: true, data: response };
  } catch (e) {
    console.log("didn't reach network");
    return { success: false, error: e };
  }
}

// sends a sequence to the server
export async function sendSequence(ip: string, name: string, sequence: string, config: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/sequence`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'PUT',
      body: JSON.stringify({
        'name': name,
        'configuration_id': config,
        'script': sequence
      }),
    });
    console.log('sent sequence to server');
    return response;
  } catch(e) {
    return e;
  }
}

// function to receive sequences from the sever
export async function getSequences(ip: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/sequence`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
    });
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to run a sequence
export async function runSequence(ip: string, name: string, override: boolean) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/run-sequence`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({
        'name': name,
        'force': override
      }),
    });
    console.log('sent sequence to server to run');
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to calibrate sensors
export async function sendCalibrate(ip: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/calibrate`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
    });
    console.log('sent calibration command');
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to send system-wide abort
export async function sendAbort(ip: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/abort`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
    });
    console.log('sent abort command');
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to stop an individual sequence
export async function stopSequence(ip: string, name: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/stop-sequence`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({
        'name': name
      }),
    });
    console.log('sent command to stop sequence');
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to enable or disable camera
export async function sendCameraAction(ip: string, val: boolean) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/camera`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({
        'enabled': val
      }),
    });
    if (response.ok) {
      console.log("camera: success");
    } else {
      console.log("camera: " + response.status);
    }
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to arm or disarm lugs
export async function sendArmLugsAction(ip: string, val: boolean) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/arm-lugs`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({
        'armed': val
      }),
    });
    if (response.ok) {
      console.log("arm lugs: success");
    } else {
      console.log("arm lugs: " + response.status);
    }
    return await response.json();
  } catch(e) {
    return e;
  }
}

// function to detonate or de-detonate lugs
export async function sendDetonateLugsAction(ip: string, val: boolean) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/detonate-lugs`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({
        'enabled': val
      }),
    });
    if (response.ok) {
      console.log("detonate lugs: success");
    } else {
      console.log("detonate lugs: " + response.status);
    }
    return await response.json();
  } catch(e) {
    return e;
  }
}

export async function getTelemetryStats(ip: string) {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/data/telemetry-stats`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
    });
    return await response.json() as TelemetryStatsResponse;
  } catch(e) {
    return e;
  }
}

export async function sendRecoGuiCommand(ip: string, command: RecoGuiCommandRequest): Promise<Response | Error> {
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/reco-command`, {
      headers: new Headers({ 'Content-Type': 'application/json' }),
      method: 'POST',
      body: JSON.stringify(command),
    });
    console.log('sent RECO GUI command:', command.message_type);
    return response;
  } catch (e) {
    return e as Error;
  }
}

// function to send a CTV operations command (arm EC, start flight, ...) to the
// flight computer through servo. ok means servo forwarded it, not that the
// flight computer acted on it: watch ctv status for that.
export async function sendCtvCommand(ip: string, command: CtvOperatorCommand): Promise<{ ok: boolean, error?: string }> {
  return postCtvCommand(ip, command);
}

// function to choose the gain schedule (hop) the next start flies: an index
// into the status's gain_sets. The flight computer takes it only on the ground
// (idle or landed); watch gain_set in the status for whether it did.
export async function sendCtvGainSelection(ip: string, index: number): Promise<{ ok: boolean, error?: string }> {
  return postCtvCommand(ip, { select_gains: index });
}

export async function sendCtvStartHop(ip: string, hop: Pick<CtvGainSet, "name" | "gains">): Promise<{ ok: boolean, error?: string }> {
  return postCtvCommand(ip, { start_hop: hop });
}

async function postCtvCommand(
  ip: string,
  command: CtvOperatorCommand | { select_gains: number } | { start_hop: Pick<CtvGainSet, "name" | "gains"> },
): Promise<{ ok: boolean, error?: string }> {
  const name = JSON.stringify(command);
  try {
    const response = await fetch(`http://${ip}:${SERVER_PORT}/operator/ctv-command`, {
      headers: new Headers({ 'Content-Type': 'application/json'}),
      method: 'POST',
      body: JSON.stringify({ command }),
    });
    if (response.ok) {
      console.log('ctv command ' + name + ': success');
      return { ok: true };
    }
    const body = await response.text();
    console.log('ctv command ' + name + ': ' + response.status);
    return { ok: false, error: body || `HTTP ${response.status}` };
  } catch (e) {
    return { ok: false, error: `could not reach servo: ${e}` };
  }
}

// function to open a stream to receive data on
export async function openStream(ip: string, source: TelemetrySource = currentDataSource()) {
  try {
    const nextSocket = new WebSocket(`ws://${ip}:${SERVER_PORT}/data/forward?source=${source}`);
    const previousSocket = activeStreamSocket;
    activeStreamSocket = nextSocket;
    if (previousSocket != null) {
      previousSocket.close();
    }
    nextSocket.onopen = async (_event) => {
      if (activeStreamSocket !== nextSocket) {
        return;
      }
      if (!firstTime && reconnectingStream) {
        await invoke('update_is_connected', {window: appWindow, value: true});
        invoke('add_alert', {window: appWindow,
          value: {time: (new Date()).toLocaleTimeString(), agent: Agent.GUI.toString(), message: "Reconnected to Servo"} as Alert
        });
      }
      reconnectingStream = false;
      firstTime = false;
    }
    nextSocket.onmessage = async (event) => {
      if (activeStreamSocket !== nextSocket) {
        return;
      }
      try {
        const data = event.data.toString();
        const parsed_data = await JSON.parse(data) as StreamState;
        // console.log(parsed_data);
        emit('device_update', parsed_data);
        emit('activity', 0);
      } catch (e) {
        console.log('could not parse data or equivalent:', e);
      }
    };
    nextSocket.onclose = async (event) => {
      if (activeStreamSocket !== nextSocket) {
        return;
      }

      activeStreamSocket = null;
      console.log('closed:', event.wasClean, event);
      await invoke('update_is_connected', {window: appWindow, value: false});
      if (!event.wasClean) {
        reconnectingStream = true;
        invoke('add_alert', {window: appWindow,
          value: {time: (new Date()).toLocaleTimeString(), agent: Agent.GUI.toString(), message: "Attempting to reconnect..."} as Alert
        });
        console.log('connection lost. attempting to reconnect..');
        emit('open_stream', { ip, source } as OpenStreamRequest);
      }
    };
    // socket.onerror = async (event) => {
    //   console.log('closed with error:', event);
    //   await invoke('update_is_connected', {window: appWindow, value: false});
    //   invoke('add_alert', {window: appWindow,
    //     value: {time: (new Date()).toLocaleTimeString(), agent: Agent.GUI.toString(), message: "Lost Connection to Servo"} as Alert
    //   });
    //   socket.close();
    // }
  } catch(e) {
    console.log("couldn't open socket!");
    console.log('attempting to reconnect..');
    emit('open_stream', { ip, source } as OpenStreamRequest);
  }
}
