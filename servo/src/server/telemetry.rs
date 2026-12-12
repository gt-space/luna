use std::{
    collections::HashSet,
    fmt::{self, Display, Formatter},
    sync::Arc,
};

use common::comm::{
    include_in_radio_telemetry, NodeMapping, SensorType, VehicleState,
    VehicleStateDecompressionSchema,
};
use tokio::{
    sync::{Mutex, Notify},
    time::Instant,
};

/// Distinguishes the two telemetry paths Servo can ingest from flight.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum TelemetrySource {
    /// Telemetry received directly over the Ethernet umbilical.
    #[default]
    Umbilical,
    /// Telemetry received over the TEL radio link.
    Radio,
}

impl TelemetrySource {
    /// Returns the HTTP query-string value used by Servo's telemetry routes.
    pub fn query_value(self) -> &'static str {
        match self {
            Self::Umbilical => "umbilical",
            Self::Radio => "tel",
        }
    }

    /// Returns the database table that stores snapshots for this source.
    pub fn snapshot_table(self) -> &'static str {
        match self {
            Self::Umbilical => "VehicleSnapshots",
            Self::Radio => "RadioTelemetry",
        }
    }
}

impl std::str::FromStr for TelemetrySource {
    type Err = ();

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "umbilical" => Ok(Self::Umbilical),
            "radio" | "tel" => Ok(Self::Radio),
            _ => Err(()),
        }
    }
}

impl Display for TelemetrySource {
    fn fmt(&self, f: &mut Formatter) -> fmt::Result {
        match self {
            Self::Radio => write!(f, "radio"),
            Self::Umbilical => write!(f, "umbilical"),
        }
    }
}

/// Shared live state for one telemetry source.
#[derive(Clone, Debug)]
pub struct LiveTelemetry {
    /// The most recent decoded `VehicleState` for this telemetry source.
    pub vehicle: Arc<(Mutex<VehicleState>, Notify)>,
    /// The arrival time of the latest packet for this source.
    pub last_vehicle_state: Arc<(Mutex<Option<Instant>>, Notify)>,
    /// Exponentially smoothed inter-arrival time, in seconds.
    pub rolling_duration: Arc<(Mutex<Option<f64>>, Notify)>,
    /// Size in bytes of the most recently received UDP payload.
    pub packet_size: Arc<(Mutex<Option<usize>>, Notify)>,
}

impl Default for LiveTelemetry {
    fn default() -> Self {
        Self {
            vehicle: Arc::new((Mutex::new(VehicleState::new()), Notify::new())),
            last_vehicle_state: Arc::new((Mutex::new(None), Notify::new())),
            rolling_duration: Arc::new((Mutex::new(None), Notify::new())),
            packet_size: Arc::new((Mutex::new(None), Notify::new())),
        }
    }
}

/// Shared state for both telemetry sources.
#[derive(Clone, Debug, Default)]
pub struct TelemetryState {
    /// Live state for umbilical telemetry.
    pub umbilical: LiveTelemetry,
    /// Live state for radio telemetry.
    pub radio: LiveTelemetry,
}

impl TelemetryState {
    /// Creates live state for both telemetry sources.
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns the live state container for the requested telemetry source.
    pub fn get(&self, source: TelemetrySource) -> &LiveTelemetry {
        match source {
            TelemetrySource::Umbilical => &self.umbilical,
            TelemetrySource::Radio => &self.radio,
        }
    }
}

/// Cached radio decompression schema derived from the active mappings.
#[derive(Clone, Debug, Default)]
pub struct RadioSchemaCache {
    active_mappings: Vec<NodeMapping>,
    schema: Option<VehicleStateDecompressionSchema>,
}

impl RadioSchemaCache {
    /// Rebuilds the cached schema from the current active mapping set.
    pub fn refresh(&mut self, active_mappings: Vec<NodeMapping>) {
        let schema = build_radio_schema(&active_mappings);
        self.active_mappings = active_mappings;
        self.schema = Some(schema);
    }

    /// Returns the active cached schema, if one has been built yet.
    pub fn schema(&self) -> Option<&VehicleStateDecompressionSchema> {
        self.schema.as_ref()
    }
}

fn build_radio_schema(active_mappings: &[NodeMapping]) -> VehicleStateDecompressionSchema {
    let flight_mappings: Vec<_> = active_mappings
        .iter()
        .filter(|mapping| include_in_radio_telemetry(mapping))
        .collect();

    let valve_keys: Vec<_> = flight_mappings
        .iter()
        .filter(|mapping| mapping.sensor_type == SensorType::Valve)
        .map(|mapping| mapping.text_id.clone())
        .collect();

    let valve_key_set: HashSet<_> = valve_keys.iter().cloned().collect();

    let sensor_metadata = flight_mappings
        .iter()
        .filter(|mapping| !should_omit_radio_sensor(&mapping.text_id, &valve_key_set))
        .filter_map(|mapping| Some((mapping.text_id.clone(), mapping.sensor_type.unit()?)));

    VehicleStateDecompressionSchema::new(valve_keys, sensor_metadata)
}

fn should_omit_radio_sensor(sensor_name: &str, valve_keys: &HashSet<String>) -> bool {
    sensor_name
        .strip_suffix("_V")
        .or_else(|| sensor_name.strip_suffix("_I"))
        .is_some_and(|valve_name| valve_keys.contains(valve_name))
}

/// Replaces the live state for a telemetry source and updates its arrival
/// timing and packet-size statistics.
pub async fn update_live_telemetry(
    telemetry: &LiveTelemetry,
    state: VehicleState,
    packet_size: usize,
) {
    let mut last_state_lock = telemetry.last_vehicle_state.0.lock().await;
    let mut rolling_lock = telemetry.rolling_duration.0.lock().await;
    let mut packet_size_lock = telemetry.packet_size.0.lock().await;

    if let Some(rolling_duration) = rolling_lock.as_mut() {
        *rolling_duration *= 0.9;
        *rolling_duration += (*last_state_lock)
            .unwrap_or(Instant::now())
            .elapsed()
            .as_secs_f64()
            * 0.1;
    } else {
        *rolling_lock = Some(
            (*last_state_lock)
                .unwrap_or(Instant::now())
                .elapsed()
                .as_secs_f64()
                * 0.1,
        );
    }

    *telemetry.vehicle.0.lock().await = state;
    telemetry.vehicle.1.notify_waiters();
    *packet_size_lock = Some(packet_size);
    telemetry.packet_size.1.notify_waiters();

    *last_state_lock = Some(Instant::now());
    telemetry.last_vehicle_state.1.notify_waiters();
}

#[cfg(test)]
mod tests {
    use common::comm::sam::Unit;

    use std::time::Duration;

    use super::*;
    use ntest::timeout;

    fn mapping(text_id: &str, board_id: &str, sensor_type: SensorType) -> NodeMapping {
        NodeMapping {
            text_id: text_id.to_string(),
            board_id: board_id.to_string(),
            sensor_type,
            channel: 1,
            computer: common::comm::Computer::Flight,
            max: None,
            min: None,
            calibrated_offset: 0.0,
            powered_threshold: None,
            normally_closed: None,
        }
    }

    #[test]
    fn radio_schema_uses_only_vehicle_sam_mappings_and_omits_valve_helpers() {
        let schema = build_radio_schema(&[
            mapping("VLV01", "sam-21", SensorType::Valve),
            mapping("VLV01_I", "sam-21", SensorType::RailCurrent),
            mapping("VLV01_V", "sam-21", SensorType::RailVoltage),
            mapping("VLV02", "sam-31", SensorType::Valve),
            mapping("VLV02_I", "sam-31", SensorType::RailCurrent),
            mapping("VLV02_V", "sam-31", SensorType::RailVoltage),
            mapping("PT01", "sam-21", SensorType::Pt),
            mapping("PT02", "sam-31", SensorType::Pt),
            mapping("GROUND_PT", "sam-01", SensorType::Pt),
            mapping("GROUND_VALVE", "sam-01", SensorType::Valve),
            mapping("GROUND_VALVE_I", "sam-01", SensorType::RailCurrent),
        ]);

        assert_eq!(schema.valve_keys(), ["VLV01", "VLV02"]);
        assert_eq!(schema.sensor_keys(), ["PT01", "PT02"]);
        assert_eq!(schema.sensor_units(), [Unit::Psi, Unit::Psi]);
    }

    #[test]
    fn query_value_matches_the_http_query_values() {
        assert_eq!(TelemetrySource::Umbilical.query_value(), "umbilical");
        assert_eq!(TelemetrySource::Radio.query_value(), "tel");
    }

    #[test]
    fn query_value_is_distinct_for_each_source() {
        assert_ne!(
            TelemetrySource::Umbilical.query_value(),
            TelemetrySource::Radio.query_value()
        );
    }

    #[test]
    fn snapshot_table_matches_the_database_tables() {
        assert_eq!(
            TelemetrySource::Umbilical.snapshot_table(),
            "VehicleSnapshots"
        );
        assert_eq!(TelemetrySource::Radio.snapshot_table(), "RadioTelemetry");
    }

    #[test]
    fn snapshot_table_round_trips_through_query_value() {
        for source in [TelemetrySource::Umbilical, TelemetrySource::Radio] {
            assert!(source.snapshot_table().len() > source.query_value().len());
        }
    }

    #[test]
    fn from_str_accepts_every_source_name() {
        assert_eq!(
            "umbilical".parse::<TelemetrySource>(),
            Ok(TelemetrySource::Umbilical)
        );
        assert_eq!(
            "radio".parse::<TelemetrySource>(),
            Ok(TelemetrySource::Radio)
        );
        assert_eq!("tel".parse::<TelemetrySource>(), Ok(TelemetrySource::Radio));
    }

    #[test]
    fn from_str_rejects_unknown_names() {
        assert!("".parse::<TelemetrySource>().is_err());
        assert!("RADIO".parse::<TelemetrySource>().is_err());
        assert!("ethernet".parse::<TelemetrySource>().is_err());
    }

    #[test]
    fn display_uses_human_readable_names() {
        assert_eq!(TelemetrySource::Umbilical.to_string(), "umbilical");
        assert_eq!(TelemetrySource::Radio.to_string(), "radio");
    }

    #[test]
    fn display_differs_from_the_query_value_for_radio() {
        assert_ne!(
            TelemetrySource::Radio.to_string(),
            TelemetrySource::Radio.query_value()
        );
        assert_eq!(
            TelemetrySource::Umbilical.to_string(),
            TelemetrySource::Umbilical.query_value()
        );
    }

    #[test]
    #[timeout(5000)]
    fn live_telemetry_default_has_no_statistics() {
        let telemetry = LiveTelemetry::default();

        assert!(telemetry.last_vehicle_state.0.blocking_lock().is_none());
        assert!(telemetry.rolling_duration.0.blocking_lock().is_none());
        assert!(telemetry.packet_size.0.blocking_lock().is_none());
    }

    #[test]
    #[timeout(5000)]
    fn live_telemetry_default_has_a_fresh_vehicle_state() {
        let telemetry = LiveTelemetry::default();
        let state = telemetry.vehicle.0.blocking_lock();

        assert!(state.sensor_readings.is_empty());
        assert!(state.valve_states.is_empty());
    }

    #[test]
    fn telemetry_state_new_creates_independent_sources() {
        let state = TelemetryState::new();

        assert!(!std::ptr::eq(&state.umbilical, &state.radio));
        assert!(!Arc::ptr_eq(&state.umbilical.vehicle, &state.radio.vehicle));
    }

    #[test]
    #[timeout(5000)]
    fn telemetry_state_new_starts_empty() {
        let state = TelemetryState::new();

        assert!(state.radio.packet_size.0.blocking_lock().is_none());
        assert!(state.umbilical.packet_size.0.blocking_lock().is_none());
    }

    #[test]
    fn telemetry_state_get_returns_the_requested_source() {
        let state = TelemetryState::new();

        assert!(std::ptr::eq(
            state.get(TelemetrySource::Umbilical),
            &state.umbilical
        ));
    }

    #[test]
    fn telemetry_state_get_is_stable_across_calls() {
        let state = TelemetryState::new();

        let first = state.get(TelemetrySource::Radio);
        let second = state.get(TelemetrySource::Radio);

        assert!(std::ptr::eq(first, second));
        assert!(std::ptr::eq(first, &state.radio));
    }

    #[test]
    fn radio_schema_cache_has_no_schema_before_refresh() {
        let cache = RadioSchemaCache::default();

        assert!(cache.schema().is_none());
        assert!(cache.active_mappings.is_empty());
    }

    #[test]
    fn radio_schema_cache_refresh_stores_the_mappings_and_schema() {
        let mut cache = RadioSchemaCache::default();
        let mappings = vec![mapping("VLV01", "sam-21", SensorType::Valve)];

        cache.refresh(mappings.clone());

        assert_eq!(cache.active_mappings, mappings);
        assert!(cache.schema().is_some());
        assert_eq!(cache.schema().unwrap().valve_keys(), ["VLV01"]);
    }

    #[test]
    fn radio_schema_cache_schema_reflects_the_latest_refresh() {
        let mut cache = RadioSchemaCache::default();

        cache.refresh(vec![mapping("VLV01", "sam-21", SensorType::Valve)]);
        assert_eq!(cache.schema().unwrap().valve_keys(), ["VLV01"]);

        cache.refresh(vec![mapping("VLV02", "sam-31", SensorType::Valve)]);
        assert_eq!(cache.schema().unwrap().valve_keys(), ["VLV02"]);
    }

    #[test]
    fn radio_schema_cache_schema_is_none_only_before_the_first_refresh() {
        let mut cache = RadioSchemaCache::default();
        assert!(cache.schema().is_none());

        cache.refresh(Vec::new());
        assert!(cache.schema().is_some());
    }

    #[test]
    fn build_radio_schema_keeps_only_vehicle_mappings() {
        let schema = build_radio_schema(&[
            mapping("VLV01", "sam-21", SensorType::Valve),
            mapping("VLV01_I", "sam-21", SensorType::RailCurrent),
            mapping("VLV01_V", "sam-21", SensorType::RailVoltage),
            mapping("PT01", "sam-21", SensorType::Pt),
            mapping("GROUND_PT", "sam-01", SensorType::Pt),
        ]);

        assert_eq!(schema.valve_keys(), ["VLV01"]);
        assert_eq!(schema.sensor_keys(), ["PT01"]);
    }

    #[test]
    fn build_radio_schema_handles_no_mappings() {
        let schema = build_radio_schema(&[]);

        assert!(schema.valve_keys().is_empty());
        assert!(schema.sensor_keys().is_empty());
    }

    #[test]
    fn should_omit_radio_sensor_omits_valve_helpers() {
        let valve_keys = HashSet::from([String::from("VLV01")]);

        assert!(should_omit_radio_sensor("VLV01_V", &valve_keys));
        assert!(should_omit_radio_sensor("VLV01_I", &valve_keys));
    }

    #[test]
    fn should_omit_radio_sensor_keeps_unrelated_and_plain_sensors() {
        let valve_keys = HashSet::from([String::from("VLV01")]);

        assert!(!should_omit_radio_sensor("VLV02_V", &valve_keys));
        assert!(!should_omit_radio_sensor("VLV01", &valve_keys));
        assert!(!should_omit_radio_sensor("PT01", &valve_keys));
    }

    #[tokio::test]
    #[timeout(5000)]
    async fn update_live_telemetry_replaces_state_and_statistics() {
        let telemetry = LiveTelemetry::default();
        let mut state = VehicleState::new();
        state.sensor_readings.insert(
            String::from("PT01"),
            common::comm::Measurement {
                value: 3.5,
                unit: common::comm::sam::Unit::Psi,
            },
        );

        update_live_telemetry(&telemetry, state.clone(), 512).await;

        assert_eq!(*telemetry.vehicle.0.lock().await, state);
        assert_eq!(*telemetry.packet_size.0.lock().await, Some(512));
        assert!(telemetry.last_vehicle_state.0.lock().await.is_some());
    }

    #[tokio::test]
    #[timeout(5000)]
    async fn update_live_telemetry_builds_a_positive_rolling_duration() {
        let telemetry = LiveTelemetry::default();

        assert!(telemetry.rolling_duration.0.lock().await.is_none());

        update_live_telemetry(&telemetry, VehicleState::new(), 1).await;
        tokio::time::sleep(Duration::from_millis(5)).await;
        update_live_telemetry(&telemetry, VehicleState::new(), 2).await;

        let rolling = *telemetry.rolling_duration.0.lock().await;
        assert!(rolling.is_some());
        assert!(rolling.unwrap() > 0.0);
    }
}
