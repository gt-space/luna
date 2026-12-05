/** @file LSM6DSV32X.h
 * @brief Minimal LSM6DSV32X driver (ST DS13511): log-only IMU, not fed to the EKF.
 *
 * Configured at 480 Hz high-performance, +-16 g, +-4000 dps. Outputs are in the
 * vehicle body frame (same remap as the ASM330): m/s^2, rad/s, degC.
 */
#ifndef LSM6DSV32X_H
#define LSM6DSV32X_H

#include <stdbool.h>
#include "arm_math_types.h"
#include "SPI_Device.h"

#define LSM6DSV32X_WHO_AM_I_VAL 0x70U

/** CTRL1..CTRL8 as read back at the end of init, for the debugger.
 *  Expect [0]=0x08, [1]=0x08, [5] low nibble 0xC, [7] low 2 bits 0x2. */
extern uint8_t lsm6dsv32x_ctrl[8];

/** Reset and configure the sensor. Returns false if WHO_AM_I does not match
 *  or any setting fails to read back (see lsm6dsv32x_ctrl). */
bool lsm6dsv32x_init(spi_device_t *dev);

/** Burst-read temperature, gyro and accel. Returns false on SPI error. */
bool lsm6dsv32x_read(spi_device_t *dev, float32_t accel[3], float32_t gyro[3],
                     float32_t *temp);

#endif
