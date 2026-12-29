#pragma once

/*
 * RadioProtocol.h
 * Builds telemetry frames and picks command frames out of the received bytes.
 * The format is PROTOCOL.md in the ground-station-code repo. No HAL code in here.
 */

#include <stdint.h>

#define TELEMETRY_FRAME_SIZE    46      // 2 sync + type + length + 40 payload + 2 CRC
#define COMMAND_FRAME_SIZE      10      // 2 sync + type + length + 4 payload + 2 CRC
#define ROCKET_ID               0xCC01

// Telemetry flag bits
#define FLAG_ARMED                  0x01
#define FLAG_IMU_OK                 0x02
#define FLAG_BARO_OK                0x04
#define FLAG_FLASH_OK               0x08
#define FLAG_LOGGING                0x10
#define FLAG_GIMBAL_AT_LIMIT        0x20
#define FLAG_ORIENTATION_PLACEHOLDER 0x40

// In normal units, the encoder converts to the frame's integers
typedef struct {
    uint16_t sequence;
    uint32_t time_ms;
    uint8_t state;
    uint8_t flags;
    float accel_g[3];
    float gyro_dps[3];
    float altitude_m;
    float pressure_pa;
    float temperature_c;
    float tilt_deg[2];
    float gimbal_deg[2];
    uint8_t command_id;
    uint8_t command_result;
} Telemetry;

// Keeps the last COMMAND_FRAME_SIZE bytes received
typedef struct {
    uint8_t window[COMMAND_FRAME_SIZE];
} CommandParser;

// CRC-16/CCITT-FALSE
uint16_t Radio_Crc16(const uint8_t *data, uint32_t length);

void Radio_EncodeTelemetry(const Telemetry *telemetry, uint8_t frame[TELEMETRY_FRAME_SIZE]);

// Feed every received byte in. Returns 1 when that byte completes a good command
// frame for this rocket.
int Radio_ParseByte(CommandParser *parser, uint8_t byte, uint8_t *command_id, uint8_t *command);
