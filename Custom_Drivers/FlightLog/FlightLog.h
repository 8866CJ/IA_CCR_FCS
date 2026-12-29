#pragma once

/*
 * FlightLog.h
 * What gets logged, and the RAM buffer that holds the last second of it.
 * No HAL code in here, so it can be tested on a PC.
 *
 * =====================================================================
 *  LOG FORMAT, VERSION 1  (for whoever writes the decoder)
 * =====================================================================
 *  W25Q_LogData() stores each entry as  [record][1 byte = record length].
 *  Entries are back to back from flash address 0. All numbers are little endian,
 *  floats are IEEE 754 single precision, and there is no padding.
 *  Byte 0 of a record is its type, byte 1 the format version, so a decoder can read
 *  forward from address 0: read the type, you know the length, check the length byte.
 *  A failed write or a power cut can leave one broken record: if the check fails,
 *  step forward one byte at a time until type, version and length byte line up again.
 *
 *  Type 1, flight record, 100 bytes, one per 10 ms loop:
 *     0 u8  type = 1
 *     1 u8  version = 1
 *     2 u8  flight state (0 PAD_IDLE .. 3 DESCENT)
 *     3 u8  flags, same bits as the telemetry flags in PROTOCOL.md
 *     4 u32 time since boot, ms
 *     8 u16 records lost so far (stops at 65535)
 *    10 u16 loop dt, ms
 *    12 u8  saturation: bit 0 = gimbal X at limit, bit 1 = gimbal Y
 *    13 u8  1 = pressure and temperature are new this loop
 *    14 u8  last radio command id
 *    15 u8  its result
 *    16 f32 x3  accel X Y Z, g, rocket axes (a failed read repeats the old value,
 *               check the IMU ok flag)
 *    28 f32 x3  gyro X Y Z, deg/s
 *    40 f32 x2  filtered gyro X Y, deg/s (what the D term uses)
 *    48 f32     pressure, Pa
 *    52 f32     temperature, C
 *    56 f32     altitude above the pad, m
 *    60 f32 x2  tilt X Y, deg (target is 0, so error = -tilt)
 *    68 f32 x2  P term X Y, deg
 *    76 f32 x2  I term X Y, deg
 *    84 f32 x2  D term X Y, deg
 *    92 f32 x2  gimbal command X Y, deg
 *
 *  Type 2, settings record, 80 bytes, written when logging starts for a flight:
 *  the layout is the SettingsRecord struct below, in order.
 *  Because it is written when the flight starts, it comes BEFORE the last-second
 *  records from the pad, whose time_ms is slightly earlier than its own.
 */

#include "../FlightControl/FlightControl.h"
#include <stdint.h>

#define FLIGHT_LOG_VERSION      1
#define RECORD_TYPE_FLIGHT      1
#define RECORD_TYPE_SETTINGS    2
#define SOFTWARE_VERSION        "IA-CCR FCS 0.1"    // max 15 characters
#define LOG_RING_SIZE           100                 // records, 1 s at 100 Hz

typedef struct {
    uint8_t type;
    uint8_t version;
    uint8_t state;
    uint8_t flags;
    uint32_t time_ms;
    uint16_t dropped_records;
    uint16_t dt_ms;
    uint8_t saturation;
    uint8_t baro_new;
    uint8_t command_id;
    uint8_t command_result;
    float accel_g[3];
    float gyro_dps[3];
    float gyro_filtered_dps[2];
    float pressure_pa;
    float temperature_c;
    float altitude_m;
    float tilt_deg[2];
    float p_deg[2];
    float i_deg[2];
    float d_deg[2];
    float gimbal_deg[2];
} FlightRecord;

typedef struct {
    uint8_t type;                   // offset 0
    uint8_t version;                // 1
    uint16_t loop_ms;               // 2
    uint32_t time_ms;               // 4
    char software[16];              // 8   text, zero terminated
    float kp, ki, kd;               // 24
    float gimbal_limit_deg;         // 36
    float gyro_filter_hz;           // 40
    float launch_accel_g;           // 44
    float burnout_accel_g;          // 48
    float apogee_drop_m;            // 52
    float pid_sign[2];              // 56
    float imu_sign[3];              // 64  rocket X Y Z
    uint8_t imu_from[3];            // 76  which chip axis feeds rocket X Y Z
    uint8_t orientation_placeholder;// 79
} SettingsRecord;

_Static_assert(sizeof(FlightRecord) == 100, "update the log format notes and version");
_Static_assert(sizeof(SettingsRecord) == 80, "update the log format notes and version");

// Holds the newest LOG_RING_SIZE records, oldest first out
typedef struct {
    FlightRecord records[LOG_RING_SIZE];
    uint16_t oldest;
    uint16_t count;
} LogRing;

// Adds a record. Returns 1 if the ring was full and the oldest one was thrown away.
int LogRing_Push(LogRing *ring, const FlightRecord *record);

// The oldest record, or NULL if empty. Stays in the ring until LogRing_Pop().
const FlightRecord *LogRing_Oldest(const LogRing *ring);
void LogRing_Pop(LogRing *ring);

void FlightLog_MakeSettings(SettingsRecord *settings, uint32_t time_ms, uint16_t loop_ms);
