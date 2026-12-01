use std::{
    thread::sleep,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

use common::comm::{gpio::PinValue::Low, sslep::SslepDataPoint, ADCFamily, ADCKind, SSLEPADC};

use crate::data::generate_data_point;

const ADC_DRDY_TIMEOUT: Duration = Duration::from_micros(1000);

const POWER_ADC_CHANNELS: u8 = 6;
const CURRENT_LOOP_ADC_CHANNELS: u8 = 3;

// Inverse of front-end gains from Power.SchDoc:
// AIN0: ISNS-P3V3  -> Gain = 2.2 V/A        => * (1.0 / 2.2)
// AIN1: VSNS-P3V3  -> Gain = 1/2 V/V        => * 2.0
// AIN2: ISNS-P5V0  -> Gain = 0.4 V/A        => * (1.0 / 0.4)
// AIN3: VSNS-P5V0  -> Gain = 6.04/16.04 V/V => * (16.04 / 6.04)
// AIN4: ISNS-P12V0 -> Gain = 0.4 V/A        => * (1.0 / 0.4)
// AIN5: VSNS-P12V0 -> Gain = 1/11 V/V       => * 11.0
const POWER_CHANNEL_SCALES: [f64; POWER_ADC_CHANNELS as usize] =
    [1.0 / 2.2, 2.0, 1.0 / 0.4, 16.04 / 6.04, 1.0 / 0.4, 11.0];

// Current_Loop.SchDoc uses a 100 ohm shunt (0.4-2.0 V for 4-20 mA),
// scaled by 2.0 to match SAM Rev4 and flight2's 0.8-4.0 V PT formula.
const CURRENT_LOOP_SCALE: f64 = 2.0;

// The ADCs must be constructed in this order:
// 0 = Power ADC
// 1 = Current Loop ADC
fn validate_adcs(adcs: &[Box<dyn ADCFamily>]) {
    assert_eq!(adcs.len(), 2, "SSLEP expects two ADCs");

    assert!(
        matches!(adcs[0].kind(), ADCKind::Sslep(SSLEPADC::Power)),
        "ADC 0 must be the Power ADC"
    );

    assert!(
        matches!(adcs[1].kind(), ADCKind::Sslep(SSLEPADC::CurrentLoopPt)),
        "ADC 1 must be the Current Loop ADC"
    );
}

/// Initializes both ADS124S06 ADCs with SAM-aligned register defaults.
pub fn init_adcs(adcs: &mut [Box<dyn ADCFamily>]) {
    validate_adcs(adcs);

    for adc in adcs.iter_mut() {
        print!("ADC {:?} regs (before init): [", adc.kind());
        for reg_value in adc.spi_read_all_regs().unwrap().iter() {
            print!("{reg_value:x} ");
        }
        println!("]");

        // mux register
        adc.set_positive_input_channel(0).unwrap();
        adc.set_negative_input_channel_to_aincom().unwrap();

        // pga register
        adc.set_programmable_conversion_delay(14).unwrap();
        adc.set_pga_gain(1).unwrap();
        adc.disable_pga().unwrap();

        // datarate register (internal 4.096 MHz clock per ADS124S06 schematic)
        adc.disable_global_chop().unwrap();
        adc.enable_internal_clock_disable_external().unwrap();
        adc.enable_continious_conversion_mode().unwrap();
        adc.enable_low_latency_filter().unwrap();
        adc.set_data_rate(4000.0).unwrap();

        // ref register (internal 2.5V reference)
        adc.disable_reference_monitor().unwrap();
        adc.enable_positive_reference_buffer().unwrap();
        adc.enable_negative_reference_buffer().unwrap();
        adc.set_ref_input_internal_2v5_ref().unwrap();
        adc.enable_internal_voltage_reference_on_pwr_down().unwrap();

        // idacmag register
        adc.disable_pga_output_monitoring().unwrap();
        adc.open_low_side_pwr_switch().unwrap();
        adc.set_idac_magnitude(0).unwrap();

        // idacmux register
        adc.disable_idac1().unwrap();
        adc.disable_idac2().unwrap();

        // vbias register
        adc.disable_vbias().unwrap();

        // system monitor register
        adc.disable_system_monitoring().unwrap();
        adc.disable_spi_timeout().unwrap();
        adc.disable_crc_byte().unwrap();
        adc.disable_status_byte().unwrap();

        match adc.kind() {
            ADCKind::Sslep(SSLEPADC::Power | SSLEPADC::CurrentLoopPt) => {}
            other => panic!("Unexpected ADC kind for SSLEP: {other:?}"),
        }

        print!("ADC {:?} regs (after init): [", adc.kind());
        for reg_value in adc.spi_read_all_regs().unwrap().iter() {
            print!("{reg_value:x} ");
        }
        println!("]");
    }
}

/// Commands each ADC to start collecting continuous conversions.
pub fn start_adcs(adcs: &mut [Box<dyn ADCFamily>]) {
    validate_adcs(adcs);

    for (index, adc) in adcs.iter_mut().enumerate() {
        if let Err(e) = adc.spi_start_conversion() {
            eprintln!("ADC {index} failed to start: {e:?}");
        }
    }
}

/// Stops both ADCs and resets input muxing back to AIN0.
pub fn reset_adcs(adcs: &mut [Box<dyn ADCFamily>]) {
    validate_adcs(adcs);

    for adc in adcs.iter_mut() {
        let _ = adc.spi_stop_conversion();

        match adc.kind() {
            ADCKind::Sslep(SSLEPADC::Power | SSLEPADC::CurrentLoopPt) => {
                let _ = adc.set_positive_input_channel(0);
            }
            other => panic!("Unexpected ADC kind for SSLEP: {other:?}"),
        }
    }
}

/// Polls DRDY like SAM: returns `true` when ready to read, `false` on timeout.
fn wait_for_drdy(adc: &dyn ADCFamily) -> bool {
    let time = Instant::now();

    loop {
        if let Some(pin_val) = adc.check_drdy() {
            if pin_val == Low {
                return true;
            } else if time.elapsed() > ADC_DRDY_TIMEOUT {
                return false;
            }
        } else {
            sleep(Duration::from_micros(700));
            return true;
        }
    }
}

/// Polls all SSLEP ADC channels using SAM's pipelined muxing loop.
pub fn poll_adcs(adcs: &mut [Box<dyn ADCFamily>]) -> Vec<SslepDataPoint> {
    validate_adcs(adcs);

    let mut datapoints =
        Vec::with_capacity((POWER_ADC_CHANNELS + CURRENT_LOOP_ADC_CHANNELS) as usize);

    for iteration in 0..POWER_ADC_CHANNELS {
        for adc in adcs.iter_mut() {
            let reached_max = adc.kind() == ADCKind::Sslep(SSLEPADC::CurrentLoopPt)
                && iteration >= CURRENT_LOOP_ADC_CHANNELS;

            if reached_max {
                continue;
            }

            if !wait_for_drdy(adc.as_ref()) {
                continue;
            }

            let calc_data: f64 = match adc.read_counts() {
                Ok(raw_data) => match adc.kind() {
                    ADCKind::Sslep(SSLEPADC::Power) => {
                        let data = adc.calc_diff_measurement(raw_data)
                            * POWER_CHANNEL_SCALES[iteration as usize];
                        let _ =
                            adc.set_positive_input_channel((iteration + 1) % POWER_ADC_CHANNELS);

                        data
                    }

                    ADCKind::Sslep(SSLEPADC::CurrentLoopPt) => {
                        let data = adc.calc_diff_measurement(raw_data) * CURRENT_LOOP_SCALE;
                        let _ = adc.set_positive_input_channel(
                            (iteration + 1) % CURRENT_LOOP_ADC_CHANNELS,
                        );

                        data
                    }

                    other => panic!("Unexpected ADC kind for SSLEP: {other:?}"),
                },

                Err(e) => {
                    eprintln!(
                        "Error reading from {:?} iteration {}: {e:?}",
                        adc.kind(),
                        iteration
                    );
                    f64::NAN
                }
            };

            let timestamp = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_secs_f64();

            let datapoint = generate_data_point(calc_data, timestamp, iteration, adc.kind());
            datapoints.push(datapoint);
        }
    }

    datapoints
}
