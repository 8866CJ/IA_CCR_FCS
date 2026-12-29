#include "LSM6DS3TR.h"

// Registers and values, checked against the LSM6DS3TR-C datasheet (DocID030071)
// and ST's official driver (github.com/STMicroelectronics/lsm6ds3tr-c-pid)
#define REG_WHO_AM_I        0x0F
#define REG_CTRL1_XL        0x10    // accel rate and range
#define REG_CTRL2_G         0x11    // gyro rate and range
#define REG_CTRL3_C         0x12
#define REG_CTRL4_C         0x13
#define REG_CTRL6_C         0x15
#define REG_CTRL8_XL        0x17    // accel filter
#define REG_STATUS          0x1E
#define REG_OUTX_L_G        0x22    // gyro X low byte, then X high, Y, Z
#define REG_OUTX_L_XL       0x28    // accel X low byte, then X high, Y, Z

#define WHO_AM_I_VALUE      0x6A
#define CTRL3_SW_RESET      0x01
#define CTRL3_BDU_IF_INC    0x44    // don't update a value mid-read, auto-increment address
#define CTRL1_416HZ_16G     0x64
#define CTRL8_LPF2_ODR_9    0xC8    // LPF2 on, ODR/9, low noise input
#define CTRL2_416HZ_2000DPS 0x6C
#define CTRL4_GYRO_LPF1_ON  0x02
#define CTRL6_GYRO_FTYPE_2  0x02
#define STATUS_ACCEL_NEW    0x01
#define STATUS_GYRO_NEW     0x02

#define ACCEL_G_PER_LSB     0.000488f   // 0.488 mg/LSB at +/-16 g
#define GYRO_DPS_PER_LSB    0.070f      // 70 mdps/LSB at +/-2000 deg/s

#define BOOT_TIME_MS        20      // datasheet: 15 ms boot after power-up
#define GYRO_START_MS       100     // app note: gyro needs 70 ms + a few samples
#define I2C_TIMEOUT_MS      5       // short, so a bad bus can't stall the flight loop

static HAL_StatusTypeDef read_registers(LSM6DS3TR_t *imu, uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(imu->hi2c, LSM6DS3TR_I2C_ADDRESS << 1, reg,
                            I2C_MEMADD_SIZE_8BIT, data, length, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef write_register(LSM6DS3TR_t *imu, uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(imu->hi2c, LSM6DS3TR_I2C_ADDRESS << 1, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef LSM6DS3TR_Init(LSM6DS3TR_t *imu, I2C_HandleTypeDef *hi2c)
{
    static const uint8_t settings[][2] = {
        { REG_CTRL3_C,  CTRL3_BDU_IF_INC },
        { REG_CTRL1_XL, CTRL1_416HZ_16G },
        { REG_CTRL8_XL, CTRL8_LPF2_ODR_9 },
        { REG_CTRL4_C,  CTRL4_GYRO_LPF1_ON },
        { REG_CTRL6_C,  CTRL6_GYRO_FTYPE_2 },
        { REG_CTRL2_G,  CTRL2_416HZ_2000DPS },
    };
    uint8_t value = 0;

    imu->hi2c = hi2c;

    while (HAL_GetTick() < BOOT_TIME_MS) {
        // only waits right after power-up
    }

    if (read_registers(imu, REG_WHO_AM_I, &value, 1) != HAL_OK || value != WHO_AM_I_VALUE) {
        return HAL_ERROR;
    }

    // Software reset so leftover settings from before a board reset are gone.
    // App note AN5130 reset flow: gyro off, accel on, then reset. The reset bit
    // clears itself when done (about 50 us).
    if (write_register(imu, REG_CTRL2_G, 0) != HAL_OK
            || write_register(imu, REG_CTRL1_XL, CTRL1_416HZ_16G) != HAL_OK
            || write_register(imu, REG_CTRL3_C, CTRL3_SW_RESET) != HAL_OK) {
        return HAL_ERROR;
    }
    int tries = 0;
    do {
        HAL_Delay(1);
        if (read_registers(imu, REG_CTRL3_C, &value, 1) != HAL_OK || ++tries > 10) {
            return HAL_ERROR;
        }
    } while (value & CTRL3_SW_RESET);

    for (unsigned i = 0; i < sizeof(settings) / sizeof(settings[0]); i++) {
        if (write_register(imu, settings[i][0], settings[i][1]) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    HAL_Delay(GYRO_START_MS);
    return HAL_OK;
}

// Reads three 16 bit values (low byte first) and converts them
static HAL_StatusTypeDef read_vector(LSM6DS3TR_t *imu, uint8_t new_data_bit, uint8_t reg,
                                     float scale, float out[3])
{
    uint8_t status = 0;
    uint8_t data[6];

    if (read_registers(imu, REG_STATUS, &status, 1) != HAL_OK || (status & new_data_bit) == 0) {
        return HAL_ERROR;
    }
    if (read_registers(imu, reg, data, sizeof(data)) != HAL_OK) {
        return HAL_ERROR;
    }
    for (int i = 0; i < 3; i++) {
        out[i] = (float)(int16_t)(data[2 * i] | (data[2 * i + 1] << 8)) * scale;
    }
    return HAL_OK;
}

HAL_StatusTypeDef LSM6DS3TR_ReadAccel(LSM6DS3TR_t *imu, float accel_g[3])
{
    return read_vector(imu, STATUS_ACCEL_NEW, REG_OUTX_L_XL, ACCEL_G_PER_LSB, accel_g);
}

HAL_StatusTypeDef LSM6DS3TR_ReadGyro(LSM6DS3TR_t *imu, float gyro_dps[3])
{
    return read_vector(imu, STATUS_GYRO_NEW, REG_OUTX_L_G, GYRO_DPS_PER_LSB, gyro_dps);
}
