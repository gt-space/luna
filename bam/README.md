# Bombus Avionics Module (BAM)

BAM is a YJSP project to fly on BOMBUS (TIAT II) built to exercise the navigation
filter and collect flight sensor data. It runs on an STM32H573RITx and gathers
inertial, magnetic, barometric, and GPS measurements so the MEKF's attitude,
position, velocity, and altitude estimates can be evaluated against real
vehicle data.

The firmware exchanges state and status data with the flight computer and
records sensor and filter data to an SD card for later analysis. It also
contains recovery logic for drogue and main parachute deployment, but the
project's main role is filter testing and data collection on the test vehicle.

## Main components

- `Core/Src/` contains the application loop, sensor drivers, flight-computer
  communication, and SD logging.
- `Core/EKF/` contains the MEKF, navigation and sensor update functions, and
  on-target EKF checks.
- `tools/bamlog_to_csv.py` converts `BAMnnnnn.BIN` flight logs to CSV.
- `BombusAvionicsModule.ioc` contains the STM32CubeMX hardware configuration.

## Build configurations

This is an STM32CubeIDE C firmware project for the STM32H573RITx. The supported
build configurations are:

- **Debug** — development build for live sensor acquisition, filter execution,
  flight-computer communication, and SD logging.
- **Release** — optimized firmware build for live sensor acquisition, filter
  execution, communication, and SD logging.
- **Performance Analysis** — enables cycle-count measurements and performance
  instrumentation for the filter and related code.
- **Flight Replay** — reads rows from `REPLAY.CSV`, feeds them through the
  navigation filter, and writes the resulting BAM-format log to the SD card.
