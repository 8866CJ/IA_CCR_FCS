#pragma once

/**
* LSM6DS3TR IMU driver for STM32 (HAL) - rocket flight configuration
*
* Bus selection (define in project settings or here):
* LSM6DS3_BUS = LSM6DS3_BUS_I2C (default) or LSM6DS3_BUS_SPI
*
* SPI: Mode 3 (CPOL=High, CPHA=2nd edge) or Mode 0, 8-bit, MSB first, <= 10 MHz,
* CS driven manually as a GPIO output.
* I2C: Fast mode (400 kHz) or Fast-mode Plus. SA0 low -> 0x6A, SA0 high -> 0x6B.
*/
#ifndef LSM6DS3TR_H
#define LSM6DS3TR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

#define LSM6DS3_BUS_SPI 1
#define LSM6DS3_BUS_I2C 2
#ifndef LSM6DS3_BUS
#define LSM6DS3_BUS LSM6DS3_BUS_I2C
#endif

/* Registers */
#define LSM6DS3_REG_FIFO_CTRL5 0x0A
#define LSM6DS3_REG_INT1_CTRL 0x0D
#define LSM6DS3_REG_INT2_CTRL 0x0E
#define LSM6DS3_REG_WHO_AM_I 0x0F
#define LSM6DS3_REG_CTRL1_XL 0x10
#define LSM6DS3_REG_CTRL2_G 0x11
#define LSM6DS3_REG_CTRL3_C 0x12
#define LSM6DS3_REG_CTRL4_C 0x13
#define LSM6DS3_REG_CTRL5_C 0x14
#define LSM6DS3_REG_CTRL6_C 0x15
#define LSM6DS3_REG_CTRL7_G 0x16
#define LSM6DS3_REG_CTRL8_XL 0x17
#define LSM6DS3_REG_CTRL9_XL 0x18
#define LSM6DS3_REG_CTRL10_C 0x19
#define LSM6DS3_REG_STATUS 0x1E
#define LSM6DS3_REG_OUT_TEMP_L 0x20
#define LSM6DS3_REG_OUTX_L_G 0x22


#define LSM6DS3_ID_DS3 0x69
#define LSM6DS3_ID_DS3_C 0x6A

/* Config enums (values are pre-shifted register bits) */
typedef enum {
LSM6DS3_ODR_OFF = 0x0,
LSM6DS3_ODR_12_5 = 0x1,
LSM6DS3_ODR_26 = 0x2,
LSM6DS3_ODR_52 = 0x3,
LSM6DS3_ODR_104 = 0x4,
LSM6DS3_ODR_208 = 0x5,
LSM6DS3_ODR_416 = 0x6,
LSM6DS3_ODR_833 = 0x7,
LSM6DS3_ODR_1660 = 0x8,
LSM6DS3_ODR_3330 = 0x9,
LSM6DS3_ODR_6660 = 0xA
} LSM6DS3_ODR_t;

typedef enum {
LSM6DS3_XL_2G = 0x00,
LSM6DS3_XL_16G = 0x04,
LSM6DS3_XL_4G = 0x08,
LSM6DS3_XL_8G = 0x0C
} LSM6DS3_XL_FS_t;

typedef enum {
LSM6DS3_G_245DPS = 0x00,
LSM6DS3_G_500DPS = 0x04,
LSM6DS3_G_1000DPS = 0x08,
LSM6DS3_G_2000DPS = 0x0C
} LSM6DS3_G_FS_t;


typedef enum {
LSM6DS3_LPF2_ODR_50 = 0,
LSM6DS3_LPF2_ODR_100 = 1,
LSM6DS3_LPF2_ODR_9 = 2,
LSM6DS3_LPF2_ODR_400 = 3
} LSM6DS3_LPF2_t;

typedef enum {
LSM6DS3_OK = 0,
LSM6DS3_ERR_BUS,
LSM6DS3_ERR_ID,
LSM6DS3_ERR_TIMEOUT,
LSM6DS3_ERR_VERIFY,
LSM6DS3_ERR_NOT_STILL,
LSM6DS3_ERR_PARAM
} LSM6DS3_Status;

typedef struct {
LSM6DS3_ODR_t accel_odr;
LSM6DS3_XL_FS_t accel_fs;
bool accel_lpf2;
LSM6DS3_LPF2_t accel_lpf2_cutoff;
LSM6DS3_ODR_t gyro_odr;
LSM6DS3_G_FS_t gyro_fs;
bool int1_drdy;
} LSM6DS3_Config_t;


#define LSM6DS3_ROCKET_CONFIG { \
.accel_odr = LSM6DS3_ODR_833, .accel_fs = LSM6DS3_XL_16G, \
.accel_lpf2 = true, .accel_lpf2_cutoff = LSM6DS3_LPF2_ODR_9, \
.gyro_odr = LSM6DS3_ODR_833, .gyro_fs = LSM6DS3_G_2000DPS, \
.int1_drdy = true }

typedef struct {
int16_t ax, ay, az;
int16_t gx, gy, gz;
} LSM6DS3_Raw_t;

typedef struct {
float ax, ay, az;
float gx, gy, gz;
} LSM6DS3_Data_t;

typedef struct {
#if LSM6DS3_BUS == LSM6DS3_BUS_SPI
SPI_HandleTypeDef *hspi;
GPIO_TypeDef *cs_port;
uint16_t cs_pin;
#else
I2C_HandleTypeDef *hi2c;
uint8_t addr;
#endif
uint32_t timeout_ms;
float accel_sens;
float gyro_sens;
float gyro_bias[3];
uint8_t who_am_i;
} LSM6DS3_t;

/* API*/
#if LSM6DS3_BUS == LSM6DS3_BUS_SPI
LSM6DS3_Status LSM6DS3_Init(LSM6DS3_t *dev, SPI_HandleTypeDef *hspi,
GPIO_TypeDef *cs_port, uint16_t cs_pin,
const LSM6DS3_Config_t *cfg);
#else
LSM6DS3_Status LSM6DS3_Init(LSM6DS3_t *dev, I2C_HandleTypeDef *hi2c,
uint8_t addr7, const LSM6DS3_Config_t *cfg);
#endif

LSM6DS3_Status LSM6DS3_ReadRaw(LSM6DS3_t *dev, LSM6DS3_Raw_t *raw);
LSM6DS3_Status LSM6DS3_ReadData(LSM6DS3_t *dev, LSM6DS3_Data_t *out);
LSM6DS3_Status LSM6DS3_ReadTemperature(LSM6DS3_t *dev, float *deg_c);
LSM6DS3_Status LSM6DS3_DataReady(LSM6DS3_t *dev, bool *accel_rdy, bool *gyro_rdy);


LSM6DS3_Status LSM6DS3_CalibrateGyro(LSM6DS3_t *dev, uint16_t samples, float max_spread_dps);


LSM6DS3_Status LSM6DS3_ReadRegs(LSM6DS3_t *dev, uint8_t reg, uint8_t *buf, uint16_t len);
LSM6DS3_Status LSM6DS3_WriteReg(LSM6DS3_t *dev, uint8_t reg, uint8_t val);

#ifdef __cplusplus
}
#endif
#endif


