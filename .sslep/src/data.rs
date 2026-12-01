use common::comm::{
    sslep::{SslepChannelType, SslepDataPoint, SslepSensorDataPoint},
    ADCKind, SSLEPADC,
};

// AIN0..=AIN5 channel types from Power.SchDoc:
// AIN0 = ISNS-P3V3,  AIN1 = VSNS-P3V3
// AIN2 = ISNS-P5V0,  AIN3 = VSNS-P5V0
// AIN4 = ISNS-P12V0, AIN5 = VSNS-P12V0
const POWER_CHANNEL_TYPES: [SslepChannelType; 6] = [
    SslepChannelType::RailCurrent,
    SslepChannelType::RailVoltage,
    SslepChannelType::RailCurrent,
    SslepChannelType::RailVoltage,
    SslepChannelType::RailCurrent,
    SslepChannelType::RailVoltage,
];

/// Builds an `SslepDataPoint` from an ADC sample and iteration index.
pub fn generate_data_point(
    data: f64,
    timestamp: f64,
    iteration: u8,
    kind: ADCKind,
) -> SslepDataPoint {
    SslepDataPoint::Sensor(SslepSensorDataPoint {
        value: data,
        timestamp,
        channel: iteration_to_channel(kind, iteration),
        channel_type: kind_to_channel_type(kind, iteration),
    })
}

/// Maps an ADC kind and polling iteration to its 1-indexed GUI channel number.
fn iteration_to_channel(kind: ADCKind, iteration: u8) -> u32 {
    let num = match kind {
        ADCKind::Sslep(SSLEPADC::Power | SSLEPADC::CurrentLoopPt) => iteration + 1,
        _ => panic!("Unexpected ADC kind for SSLEP: {kind:?}"),
    };

    num as u32
}

/// Maps an ADC kind and polling iteration to its `SslepChannelType`.
fn kind_to_channel_type(kind: ADCKind, iteration: u8) -> SslepChannelType {
    match kind {
        ADCKind::Sslep(SSLEPADC::Power) => POWER_CHANNEL_TYPES[iteration as usize],
        ADCKind::Sslep(SSLEPADC::CurrentLoopPt) => SslepChannelType::CurrentLoop,
        _ => panic!("Unexpected ADC kind for SSLEP: {kind:?}"),
    }
}
