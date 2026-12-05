/** @file LSM6DSV32X.c
 * @brief Minimal LSM6DSV32X driver. Register values from ST DS13511 Rev 2.
 */
#include "LSM6DSV32X.h"

#define REG_WHO_AM_I   0x0FU
#define REG_CTRL1      0x10U  // [6:4] OP_MODE_XL, [3:0] ODR_XL
#define REG_CTRL2      0x11U  // [6:4] OP_MODE_G,  [3:0] ODR_G
#define REG_CTRL3      0x12U  // BOOT | BDU | . | . | . | IF_INC | . | SW_RESET
#define REG_CTRL6      0x15U  // [6:4] LPF1_G_BW, [3:0] FS_G
#define REG_CTRL8      0x17U  // [7:5] HP_LPF2_XL_BW, [3] XL_DualC_EN, [1:0] FS_XL
#define REG_OUT_TEMP_L 0x20U  // 0x20..0x2D: temp, gyro XYZ, accel XYZ

#define SPI_READ       0x80U
#define SPI_TIMEOUT_MS 10U

#define CTRL3_BDU      (1U << 6)
#define CTRL3_IF_INC   (1U << 2)
#define CTRL3_SW_RESET (1U << 0)

#define ODR_480HZ      0x08U  // high-performance mode (OP_MODE = 000)
#define FS_G_4000DPS   0x0CU  // needs OIS gyro chain off (default)
#define FS_XL_16G      0x02U

#define ACCEL_SENS (0.488e-3f * 9.80665f)          // 0.488 mg/LSB at +-16 g -> m/s^2
#define GYRO_SENS  (140e-3f * 0.017453292519943f)  // 140 mdps/LSB at +-4000 dps -> rad/s
#define TEMP_SENS  (1.0f / 256.0f)                 // 256 LSB/degC, 0 LSB = 25 degC

uint8_t lsm6dsv32x_ctrl[8];

static HAL_StatusTypeDef write_reg(spi_device_t *dev, uint8_t reg, uint8_t val)
{
  uint8_t tx[2] = {reg, val};
  return SPI_Device_Transmit(dev, tx, 2U, SPI_TIMEOUT_MS);
}

static HAL_StatusTypeDef read_regs(spi_device_t *dev, uint8_t reg, uint8_t *out, uint16_t n)
{
  uint8_t addr = reg | SPI_READ;
  return SPI_Device_TransmitReceiveSeparate(dev, &addr, out, 1U, n, SPI_TIMEOUT_MS);
}

bool lsm6dsv32x_init(spi_device_t *dev)
{
  uint8_t id = 0U;
  if (read_regs(dev, REG_WHO_AM_I, &id, 1U) != HAL_OK || id != LSM6DSV32X_WHO_AM_I_VAL) {
    return false;
  }

  // Reset all control registers so a warm MCU reset starts from known state.
  // Writes made while the reset is still running are dropped, so wait it out
  // before polling (the datasheet gives no reset time; 10 ms is generous).
  write_reg(dev, REG_CTRL3, CTRL3_BDU | CTRL3_IF_INC | CTRL3_SW_RESET);
  HAL_Delay(10U);
  uint8_t ctrl3 = CTRL3_SW_RESET;
  for (uint32_t t0 = HAL_GetTick(); (ctrl3 & CTRL3_SW_RESET) && HAL_GetTick() - t0 < 10U;) {
    read_regs(dev, REG_CTRL3, &ctrl3, 1U);
  }

  write_reg(dev, REG_CTRL3, CTRL3_BDU | CTRL3_IF_INC);

  // CTRL8 bit 2 must stay 1 (DS13511 Table 67): read-modify-write the FS bits only.
  uint8_t ctrl8 = 0U;
  read_regs(dev, REG_CTRL8, &ctrl8, 1U);
  write_reg(dev, REG_CTRL8, (uint8_t)((ctrl8 & ~0x03U) | FS_XL_16G));

  uint8_t ctrl6 = 0U;
  read_regs(dev, REG_CTRL6, &ctrl6, 1U);
  write_reg(dev, REG_CTRL6, (uint8_t)((ctrl6 & ~0x0FU) | FS_G_4000DPS));

  write_reg(dev, REG_CTRL1, ODR_480HZ);
  write_reg(dev, REG_CTRL2, ODR_480HZ);

  // Verify every setting stuck; a wrong FS would silently scale the data.
  read_regs(dev, REG_CTRL1, lsm6dsv32x_ctrl, sizeof lsm6dsv32x_ctrl);
  return lsm6dsv32x_ctrl[0] == ODR_480HZ && lsm6dsv32x_ctrl[1] == ODR_480HZ &&
         (lsm6dsv32x_ctrl[REG_CTRL6 - REG_CTRL1] & 0x0FU) == FS_G_4000DPS &&
         (lsm6dsv32x_ctrl[REG_CTRL8 - REG_CTRL1] & 0x03U) == FS_XL_16G;
}

bool lsm6dsv32x_read(spi_device_t *dev, float32_t accel[3], float32_t gyro[3],
                     float32_t *temp)
{
  uint8_t raw[14];
  if (read_regs(dev, REG_OUT_TEMP_L, raw, sizeof raw) != HAL_OK) {
    return false;
  }
  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    v[i] = (int16_t)((raw[2 * i + 1] << 8) | raw[2 * i]);
  }
  *temp = 25.0f + v[0] * TEMP_SENS;
  // Sensor -> body (NED) frame, same as the ASM330: N = -z, E = x, D = -y.
  // Checked on the bench: flat -> sensor +z sees 1 g; body-E down -> sensor +x.
  gyro[0] = -v[3] * GYRO_SENS;
  gyro[1] = v[1] * GYRO_SENS;
  gyro[2] = -v[2] * GYRO_SENS;
  accel[0] = -v[6] * ACCEL_SENS;
  accel[1] = v[4] * ACCEL_SENS;
  accel[2] = -v[5] * ACCEL_SENS;
  return true;
}
