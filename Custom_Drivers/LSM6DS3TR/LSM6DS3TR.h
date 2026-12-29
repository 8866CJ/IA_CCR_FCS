#pragma once

/*
 * LSM6DS3TR.h
 * Driver for the ST LSM6DS3TR-C accelerometer + gyroscope (I2C).
 *
 * Setup needed (CubeMX / .ioc):
 *    I2C1, Fast Mode 400 kHz, PB6 = SCL, PB7 = SDA (4.7k pull-ups on the board).
 *    The chip's SA0 pin is tied low, so its I2C address is 0x6A.
 *
 * Example after MX_I2C1_Init():
 *    LSM6DS3TR_t imu;
 *    float accel_g[3], gyro_dps[3];
 *    LSM6DS3TR_Init(&imu, &hi2c1);          // takes about 120 ms
 *    LSM6DS3TR_ReadAccel(&imu, accel_g);    // X, Y, Z in g
 *    LSM6DS3TR_ReadGyro(&imu, gyro_dps);    // X, Y, Z in deg/s
 *
 * Settings: accel +/-16 g, gyro +/-2000 deg/s, both sampling at 416 Hz.
 * Filtering against motor vibration (the flight loop only reads at 100 Hz):
 *    accel low-pass LPF2 at ODR/9 = 46 Hz   (datasheet, CTRL8_XL bandwidth table)
 *    gyro  low-pass LPF1 + LPF2 = 121 Hz    (app note AN5130 table 11, FTYPE = 10)
 *
 * The axes returned here are the CHIP's axes. FlightControl maps them to rocket axes.
 */

#include "main.h"
#include <stdint.h>

#ifndef HAL_I2C_MODULE_ENABLED
#error "I2C is not enabled. Turn on I2C1 in CubeMX (see the setup notes at the top of LSM6DS3TR.h)"
#endif

#define LSM6DS3TR_I2C_ADDRESS   0x6AU   // 7 bit address with SA0 low

typedef struct {
    I2C_HandleTypeDef *hi2c;
} LSM6DS3TR_t;

// Checks the chip ID, resets it and configures it. Waits for the sensors to start up.
HAL_StatusTypeDef LSM6DS3TR_Init(LSM6DS3TR_t *imu, I2C_HandleTypeDef *hi2c);

// Both return HAL_ERROR if the chip has no NEW sample (for example it lost power and
// reset itself), so old values are never mistaken for fresh ones.
HAL_StatusTypeDef LSM6DS3TR_ReadAccel(LSM6DS3TR_t *imu, float accel_g[3]);
HAL_StatusTypeDef LSM6DS3TR_ReadGyro(LSM6DS3TR_t *imu, float gyro_dps[3]);
