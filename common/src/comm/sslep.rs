use std::{fmt, str::FromStr};

use postcard::experimental::max_size::MaxSize;
#[cfg(feature = "rusqlite")]
use rusqlite::{
    types::{
        FromSql, FromSqlError, FromSqlResult, ToSqlOutput, Value as SqlValue,
        ValueRef as SqlValueRef,
    },
    ToSql,
};
use serde::{Deserialize, Serialize};

use super::sam::Unit;

/// Represents all possible channel types reported by an SSLEP board.
#[derive(Clone, Copy, Debug, Deserialize, Eq, Hash, MaxSize, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SslepChannelType {
    /// A pressure transducer on the current-loop sensor bank.
    CurrentLoop,

    /// The voltage on a power rail of the board.
    RailVoltage,

    /// The current flowing through a power rail of the board.
    RailCurrent,

    /// Board temperature measured by an I2C TMP112 sensor.
    BoardTemperature,

    /// Temperature measured by an SPI thermocouple channel.
    Thermocouple,
}

impl SslepChannelType {
    /// Gets the associated unit for the given channel type.
    pub fn unit(&self) -> Unit {
        match self {
            Self::CurrentLoop => Unit::Psi,
            Self::RailVoltage => Unit::Volts,
            Self::RailCurrent => Unit::Amps,
            Self::BoardTemperature => Unit::Kelvin,
            Self::Thermocouple => Unit::Kelvin,
        }
    }
}

impl fmt::Display for SslepChannelType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CurrentLoop => write!(f, "current_loop"),
            Self::RailVoltage => write!(f, "rail_voltage"),
            Self::RailCurrent => write!(f, "rail_current"),
            Self::BoardTemperature => write!(f, "board_temperature"),
            Self::Thermocouple => write!(f, "thermocouple"),
        }
    }
}

impl FromStr for SslepChannelType {
    type Err = ();

    fn from_str(string: &str) -> Result<Self, Self::Err> {
        match string {
            "current_loop" => Ok(Self::CurrentLoop),
            "rail_voltage" => Ok(Self::RailVoltage),
            "rail_current" => Ok(Self::RailCurrent),
            "board_temperature" => Ok(Self::BoardTemperature),
            "thermocouple" => Ok(Self::Thermocouple),
            _ => Err(()),
        }
    }
}

#[cfg(feature = "rusqlite")]
impl ToSql for SslepChannelType {
    fn to_sql(&self) -> rusqlite::Result<ToSqlOutput<'_>> {
        Ok(ToSqlOutput::Owned(SqlValue::Text(self.to_string())))
    }
}

#[cfg(feature = "rusqlite")]
impl FromSql for SslepChannelType {
    fn column_result(value: SqlValueRef<'_>) -> FromSqlResult<Self> {
        if let SqlValueRef::Text(text) = value {
            let Ok(string) = std::str::from_utf8(text) else {
                return Err(FromSqlError::InvalidType);
            };

            Self::from_str(string).map_err(|_| FromSqlError::InvalidType)
        } else {
            Err(FromSqlError::InvalidType)
        }
    }
}

/// A single sensor data point for SSLEP.
#[derive(Clone, Debug, Deserialize, MaxSize, PartialEq, Serialize)]
pub struct SslepSensorDataPoint {
    /// The float value of the measurement.
    pub value: f64,

    /// The UNIX timestamp of when this data point was recorded.
    pub timestamp: f64,

    /// The channel that the data point was recorded from.
    pub channel: u32,

    /// The channel type of the measurement.
    pub channel_type: SslepChannelType,
}

//telemetry sample sent from sslep to flight computer
#[derive(Clone, Debug, Deserialize, MaxSize, PartialEq, Serialize)]
pub enum SslepDataPoint {
    Sensor(SslepSensorDataPoint),
    //no rbf
}

//not sure if i need sslepcontrolmessage
/// Commands sent from the servo to SSLEP.
//proposed control commands for the Pi to enable/disable parts of the circuitry

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
pub enum SslepControlMessage {
    /// Request precharge enable/disable.
    //SetPrecharge = charge the capacitors gradually before enabling main power connection
    //enables TLP241B relay
    SetPrecharge { enabled: bool },

    /// Request mains enable/disable.
    // turns on electronically controlled switch IRL540N MOSFET
    SetMains { enabled: bool },

    /// Request ESC enable/disable.
    //ESC receives PWM signal to send electric signals to power the motor
    //2 ESC channels A and B
    SetEscEnable { channel: u8, enabled: bool },

    /// Request a PWM output setting.
    // duty cycle is the percentage of time a signal stays HIGH for one complete cycle (a period)
    SetPwm { channel: u8, duty_cycle: f32 },

    /// Request an abort.
    Abort,
}
