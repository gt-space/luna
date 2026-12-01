//! Driver for the MAX6675 cold-junction-compensated K-type thermocouple-to-digital
//! converter using Linux `spidev` and a dedicated GPIO chip-select (`CS`) pin.

use std::io;

use common::comm::gpio::{GpioPin, PinMode, PinValue};
use spidev::{Spidev, SpidevOptions, SpidevTransfer, SpiModeFlags};

pub struct Max6675<CS> {
    pub spi: Spidev,
    pub cs: CS,
}

#[derive(Debug, PartialEq)]
pub enum Error {
    BusError,
    ThermocoupleDisconnected,
}

struct Reading {
    temp: u16,
    is_open: bool,
    device_id: u8,
}

impl<CS: GpioPin> Max6675<CS> {
    /// Opens `dev_path` (for example `"/dev/spidev0.0"`), configures SPI transfer settings,
    /// and sets `cs` as an output driven high (inactive).
    pub fn open(dev_path: &str, mut cs: CS) -> io::Result<Self> {
        let mut spi = Spidev::open(dev_path)?;
        let options = SpidevOptions::new()
            .bits_per_word(8)
            // Verify SPI mode (Mode 0 vs. Mode 1) against your MAX6675 hardware wiring.
            .spi_mode(SpiModeFlags::SPI_MODE_0)
            .max_speed_hz(1_000_000)
            .build();
        spi.configure(&options)?;

        cs.mode(PinMode::Output);
        cs.digital_write(PinValue::High);

        Ok(Self { spi, cs })
    }

    /// Reads the current temperature in degrees Celsius.
    pub fn get_temperature(&mut self) -> Result<f32, Error> {
        let reading = self.read_spi()?;

        if reading.is_open {
            Err(Error::ThermocoupleDisconnected)
        } else if reading.device_id != 0 {
            Err(Error::BusError)
        } else {
            Ok(reading.temp as f32 * 0.25)
        }
    }

    fn read_spi(&mut self) -> Result<Reading, Error> {
        self.cs.digital_write(PinValue::Low);

        let tx = [0u8; 2];
        let mut rx = [0u8; 2];
        let transfer_res = {
            let mut transfer = SpidevTransfer::read_write(&tx, &mut rx);
            self.spi.transfer(&mut transfer)
        };

        self.cs.digital_write(PinValue::High);

        transfer_res.map_err(|_| Error::BusError)?;

        let raw_reading: u16 = u16::from_be_bytes(rx);

        Ok(Reading {
            temp: raw_reading >> 3,
            is_open: ((raw_reading & 0b0000_0000_0000_0100) >> 2) == 1,
            device_id: ((raw_reading & 0b0000_0000_0000_0010) >> 1) as u8,
        })
    }
}