#pragma once

/*
 * FlightControl.h
 * Flight states, altitude, arm/disarm and the gimbal PID.
 * No HAL code in here, so it can be tested on a PC.
 *
 * DO NOT FLY YET: the orientation estimator is a placeholder (tilt is always 0),
 * so this version only damps rotation rate. See estimate_tilt() in FlightControl.c.
 */

#include <stdint.h>

// =====================================================================
//  SETTINGS  (every tunable number is here)
// =====================================================================

// --- Launch and burnout, using acceleration along the nose (+1 g sitting on the pad)
#define FC_LAUNCH_ACCEL_G           2.0f    // g. Our estimate: an F15-0 gives ~2.9 g average on 500 g
#define FC_LAUNCH_TIME_MS           100     // ms above that before we call it a launch
#define FC_BURNOUT_ACCEL_G          0.5f    // g. Our estimate: coasting reads 0 or negative (drag)
#define FC_BURNOUT_TIME_MS          100     // ms
#define FC_POWERED_MAX_MS           6000    // ms. F15 burns 3.45 s. Backup exit from POWERED_ASCENT
                                            // if the IMU dies mid-burn
#define FC_REST_BAND_G              0.3f    // g. Within this of 1 g = sitting still or being carried...
#define FC_REST_TIME_MS             1000    // ms ...for this long in POWERED_ASCENT = it was only a bump
#define FC_IMU_MAX_GAP_MS           50      // ms. A longer gap in IMU data restarts those timers

// --- Apogee, landing and false launch, using the barometer (10 Hz samples)
#define FC_APOGEE_DROP_M            2.0f    // m below the highest point, well above barometer noise
#define FC_APOGEE_SAMPLES           3       // new samples in a row
#define FC_FALSE_LAUNCH_MAX_ALT_M   15.0f   // m. Never got higher than this = never flew. More than
                                            // a few flights of stairs, far less than a real flight
#define FC_STILL_BAND_M             3.0f    // m. "Not moving" = stays inside this band (wide enough
                                            // for barometer noise in wind)...
#define FC_STILL_TIME_MS            10000   // ms ...for this long
#define FC_BARO_MAX_GAP_MS          500     // ms. A longer gap restarts the "not moving" timer

// --- Pad altitude zero
#define FC_PAD_PRESSURE_ALPHA       0.02f   // share of each new sample, ~5 s time constant at 10 Hz

// --- PID. PLACEHOLDER GAINS, CONTROLS MUST RETUNE: they came from an outdated
//     simulation (1.2 kg, 20 N). Units: Kp rad/rad, Ki rad/(rad*s), Kd rad/(rad/s).
//     All three are ratios of angles, so the same numbers work in degrees.
#define FC_PID_KP                   0.6533f
#define FC_PID_KI                   0.4573f
#define FC_PID_KD                   0.1493f
#define FC_GIMBAL_LIMIT_DEG         5.0f    // deg of gimbal either way (controls team)
#define FC_GYRO_FILTER_HZ           30.0f   // Hz, low-pass on the rate used by the D term
#define FC_PID_X_SIGN               1.0f    // +1 or -1, verify on the bench
#define FC_PID_Y_SIGN               1.0f    // +1 or -1, verify on the bench

// --- IMU mounting. VERIFY ON THE BENCH BEFORE FLIGHT.
//     Rocket axes: Z toward the nose, X and Y are the two gimbal axes.
//     "tilt X" is rotation ABOUT rocket X (measured by gyro X), and gimbal X is the
//     servo that pushes the rocket back around that same axis.
//     For each rocket axis: which chip axis (0 = x, 1 = y, 2 = z) and its sign.
//     The default says the chip is mounted exactly like the rocket.
#define FC_IMU_X_FROM               0
#define FC_IMU_X_SIGN               1.0f
#define FC_IMU_Y_FROM               1
#define FC_IMU_Y_SIGN               1.0f
#define FC_IMU_Z_FROM               2
#define FC_IMU_Z_SIGN               1.0f

// Set to 0 once the controls team's estimator is in (turns off telemetry flag bit 6)
#define FC_ORIENTATION_IS_PLACEHOLDER   1

// =====================================================================

typedef enum {
    PAD_IDLE = 0,
    POWERED_ASCENT = 1,
    UNPOWERED_ASCENT = 2,
    DESCENT = 3
} FlightState;

// Command numbers and results, from PROTOCOL.md
#define FC_COMMAND_ARM              1
#define FC_COMMAND_DISARM           2
#define FC_RESULT_NONE              0
#define FC_RESULT_ACCEPTED          1
#define FC_RESULT_REFUSED           2
#define FC_RESULT_UNKNOWN           3

// What the sensors said this loop (rocket axes)
typedef struct {
    uint32_t time_ms;
    float dt_s;             // measured loop time
    int imu_ok;             // 1 only if accel AND gyro are fresh this loop
    float accel_g[3];
    float gyro_dps[3];
    int baro_new;           // 1 only on the loop that got a new pressure sample
    float pressure_pa;
} FlightInputs;

typedef struct {
    float integral;         // deg * s
    float p, i, d;          // the three terms of the last update, deg
    int saturated;          // 1 = this command is at the gimbal limit
} PidAxis;

typedef struct {
    FlightState state;
    int landed;             // in DESCENT and not moving: stop logging
    int armed;
    uint8_t last_command_id;
    uint8_t last_command_result;

    float altitude_m;       // above the pad
    float peak_altitude_m;
    float last_altitude_m;  // the sample before altitude_m
    float pad_pressure_pa;  // 0 until the first good sample

    float tilt_deg[2];          // X, Y
    float rate_filtered_dps[2]; // X, Y
    PidAxis pid[2];             // X, Y
    float gimbal_deg[2];        // X, Y

    // timers used by the state machine
    uint32_t last_time_ms;
    uint32_t state_start_ms;
    uint32_t accel_time_ms;     // how long the launch/burnout condition has been true
    uint32_t rest_time_ms;      // how long it has read about 1 g in POWERED_ASCENT
    uint32_t imu_gap_ms;        // time since the last good IMU reading
    int below_peak_count;
    int still_started;
    uint32_t still_start_ms;
    uint32_t still_last_ms;
    float still_low_m;
    float still_high_m;
} FlightControl;

// Zeroes everything: PAD_IDLE and disarmed
void FlightControl_Init(FlightControl *fc);

// Call once per loop, armed or not
void FlightControl_Update(FlightControl *fc, const FlightInputs *in);

// Arm/disarm from the radio. Arm only works in PAD_IDLE, and a repeat of the last
// command id is ignored. Disarm is always obeyed, whatever its id.
void FlightControl_HandleCommand(FlightControl *fc, uint8_t command_id, uint8_t command);

// Chip axes -> rocket axes. Use it on both accel and gyro.
void FlightControl_MapImuAxes(const float chip[3], float rocket[3]);

// One PID step for one axis. Returns the gimbal angle in degrees (before the axis sign).
float PidAxis_Update(PidAxis *pid, float tilt_deg, float rate_dps, float dt_s);
