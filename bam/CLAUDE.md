# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

BAM (Bombus Avionics Module) is bare-metal C firmware for an **STM32H573RITx** (Cortex-M33, hard-float `fpv5-sp-d16`), part of the Luna avionics monorepo (`..`, mostly Rust). It is a recovery/navigation board: it reads IMU, magnetometer, barometer and GPS, runs an EKF, decides drogue/main parachute deployment, logs to SD card, and exchanges data with the flight computer (FC). Much of the code and naming is inherited from RECO (`../reco`), so "RECO" in comments and types (`reco_message_t`) refers to this board's role.

## Build

STM32CubeIDE managed-build project (`.project`, `.cproject`). Two build configurations:
- **Debug** — normal flight build.
- **Performance Analysis** — defines `PERF_ANALYSIS`: enables cycle counting via `PERF_START(n)` / `PERF_END(PERF_xxx, n)` / `PERF_PASS` (`Core/Inc/performance.h`, compile to nothing otherwise), runs perf tests at startup, and **removes the fixed-`dt` loop pacing** in the main loop.

Build and flash from CubeIDE; launch configs are `BAM Debug.launch` and `BAM Performance Analysis.launch`. The generated `Debug/makefile` and `Performance Analysis/makefile` hardcode another developer's absolute linker-script path, so `make` from those dirs needs that path fixed first (or regenerate via CubeIDE). Requires `arm-none-eabi-gcc` on PATH.

There are no host-side tests and this project is not built in CI (the root `.github/workflows` builds only Rust crates and the GUI). EKF unit tests (`Core/EKF/Src/tests.c`) run **on-target** when `EKF_TEST_SUITE` is defined; results land in `volatile bool testN` locals in `main()` for inspection in the debugger.

The root pre-commit config (trailing whitespace, end-of-file fixer, large-file check) applies to these files too.

## CubeMX code generation

`BombusAvionicsModule.ioc` is the source of truth for pins, clocks, peripherals and DMA (STM32Cube FW_H5 V1.6.0, `KeepUserCode=true`). In CubeMX-generated files (`main.c`, `stm32h5xx_it.c`, `stm32h5xx_hal_msp.c`, `FATFS/`), only edit between `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` markers — anything else is overwritten on regeneration. Change peripheral config in the `.ioc`, not in `MX_*_Init`.

Stack is deliberately large (`_Min_Stack_Size = 0x12000` in the linker scripts) because EKF matrices are stack-allocated via `CREATE_MAT_F32`.

## Architecture

**`Core/Src/main.c`** holds almost all application logic: globals, `main()` init, the super-loop, and HAL callbacks. The loop runs at a fixed `dt = 5 ms` (200 Hz), busy-waiting on `get_precise_time()` (TIM2, 10 kHz ticks; `get_system_time()` is ms).

Per iteration: handle pending launch / filter reset → gather mag/baro/ADC if their DRDY flags are set → poll GPS every 50 ms → `check_fault_pins` → read IMU → `update_EKF` → drogue check (EKF altitude falling for a sustained period, gated by `launched`, `!fallbackDR`, `ekf_enabled`, and `ekfLockoutTimer`; early trigger forces fallback to dead reckoning) → baro fading-memory filters (1st order on ground for bias, 2nd order in flight) → main check (baro altitude below threshold) → write state vector row to SD → swap double buffers.

**Interrupt-driven timing** (`HAL_TIM_PeriodElapsedCallback`): TIM13 = mag DRDY (100 Hz), TIM14 = baro DRDY (400 Hz), TIM8 = ADC trigger (ADC1 → DMA into `ADC_DATA`), TIM6 = 1 s backup drogue timer (`drouge_timer_set`), TIM5 = 20-minute "goldfish" timer that fires both stages then resets the MCU. ISRs only set flags; the main loop does the work.

**FC communication**: `doubleBuffReco[2]` (`reco_message_t`, outgoing) and `fcData[2]` (`fc_message_t`, incoming) are double-buffered; the loop writes `writeIdx` while SPI/DMA uses `sendIdx`, swapped atomically with IRQs disabled. Message types and opcodes are in `Core/Inc/comms.h`. Status/error codes (GPS fix, FatFS errors) are smuggled into float fields of the outgoing struct. Keep this struct layout in sync with the FC side of the monorepo.

**Sensors**: each driver (`ASM330LHGB1` IMU, `LIS2MDL` mag, `MS5611` baro, `ZED-F9P-02B` GPS, log-only `LSM6DSV32X` IMU) pairs an `spi_device_t` (`SPI_Device.c`: CS handling + atomic transfers) with a per-sensor handler struct (the LSM6DSV32X has none: fixed config, plain functions).

**EKF** (`Core/EKF/`): 22-element state (quaternion attitude, LLA position, velocity, biases; altitude is `x[6]`), 21×21 error covariance. Built on CMSIS-DSP `arm_matrix_instance_f32`. Convention from `Core/EKF/README`: function args are inputs (const) first, then output matrix, then its backing buffer, then other args; functions initialize the output matrix. `compute_initial_consts.c` documents the initial x/P/Q/R values.

**CControl** (`Core/CControl/`): vendored linear-algebra library (incl. f2c CLAPACK) used for eig/SVD/PSD fixes. In `../reco` it is a git submodule; here it is checked in — don't modify it.

**SD logging**: card on SPI6 with DMA (`sd_spi.c`). At boot `sd_log_open()` (`sd_logger.c`) uses FatFS once to create a per-boot `BAMnnnnn.BIN`, preallocate 64 MiB, map its sectors and erase them; after that FatFS must not be touched — a non-blocking CMD25 stream owns the card. A second IMU (LSM6DSV32X, `LSM6DSV32X.c`, IMU-A on SPI1/PC4) is read every loop and logged only (`sd_log_imu2_t`), never fed to the EKF. Each loop calls `sd_log_record()` (copy a 236-byte `sd_log_record_t` into a 32 KB RAM ring) and `sd_log_poll()` (advance the stream by at most one block, never waiting on the card). The file wraps, keeping the newest ~23 min. Decode on a PC with `python tools/bamlog_to_csv.py BAM00001.BIN` (`--selftest` to check it); keep its struct format in sync with `sd_log_record_t`/`reco_message_t`/`sd_log_imu2_t` and bump `SD_LOG_MAGIC` on layout changes. Card errors set `FATFS_WRITE_ERROR` in the FC status; `sd_log_dropped` counts samples lost to a full ring.
