#include "FlightControl.h"
#include <math.h>
#include <string.h>

#define MAX_STEP_MS     20      // a slow loop can't count as more than this toward a timer

// =====================================================================
//  CONTROLS TEAM: the orientation estimator goes here.
//  Inputs: gyro (deg/s) and accel (g) in rocket axes, and dt (s).
//  Output: fc->tilt_deg[0] (about X) and fc->tilt_deg[1] (about Y), degrees from vertical.
//  Keep any memory it needs in FlightControl so a false launch resets it, and remember
//  that the accelerometer does not measure "down" while the motor burns.
//
//  PLACEHOLDER: tilt stays 0. DO NOT FLY until this is real. With tilt 0 the
//  controller only damps rotation rate, it can't bring the rocket back upright.
// =====================================================================
static void estimate_tilt(FlightControl *fc, const float gyro_dps[3], const float accel_g[3], float dt_s)
{
    (void)gyro_dps;
    (void)accel_g;
    (void)dt_s;
    fc->tilt_deg[0] = 0.0f;
    fc->tilt_deg[1] = 0.0f;
}

static float clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

float PidAxis_Update(PidAxis *pid, float tilt_deg, float rate_dps, float dt_s)
{
    float error = 0.0f - tilt_deg;                  // target is straight up
    float new_integral = pid->integral + error * dt_s;

    pid->p = FC_PID_KP * error;
    pid->d = -FC_PID_KD * rate_dps;                 // from the gyro, not from the tilt

    // Anti-windup: only keep the new integral if the output is not at the limit
    if (fabsf(pid->p + FC_PID_KI * new_integral + pid->d) <= FC_GIMBAL_LIMIT_DEG) {
        pid->integral = new_integral;
    }
    pid->i = FC_PID_KI * pid->integral;

    float output = pid->p + pid->i + pid->d;
    pid->saturated = fabsf(output) >= FC_GIMBAL_LIMIT_DEG;

    // Minus sign: the controls team's simulation uses gimbal = -u
    return -clamp(output, FC_GIMBAL_LIMIT_DEG);
}

void FlightControl_MapImuAxes(const float chip[3], float rocket[3])
{
    rocket[0] = FC_IMU_X_SIGN * chip[FC_IMU_X_FROM];
    rocket[1] = FC_IMU_Y_SIGN * chip[FC_IMU_Y_FROM];
    rocket[2] = FC_IMU_Z_SIGN * chip[FC_IMU_Z_FROM];
}

void FlightControl_Init(FlightControl *fc)
{
    memset(fc, 0, sizeof(*fc));
}

void FlightControl_HandleCommand(FlightControl *fc, uint8_t command_id, uint8_t command)
{
    if (command_id == 0) {
        return;
    }

    // Disarm is always obeyed, even with an id we have seen before, so a restarted
    // laptop program can never have its disarm ignored (PROTOCOL.md)
    if (command == FC_COMMAND_DISARM) {
        fc->armed = 0;
        fc->last_command_id = command_id;
        fc->last_command_result = FC_RESULT_ACCEPTED;
        return;
    }

    if (command_id == fc->last_command_id) {
        return;     // the radio repeats commands until it hears back
    }
    fc->last_command_id = command_id;

    if (command != FC_COMMAND_ARM) {
        fc->last_command_result = FC_RESULT_UNKNOWN;
    } else if (fc->state != PAD_IDLE) {
        fc->last_command_result = FC_RESULT_REFUSED;
    } else {
        fc->armed = 1;
        fc->last_command_result = FC_RESULT_ACCEPTED;
    }
}

static void enter_state(FlightControl *fc, FlightState state, uint32_t now)
{
    fc->state = state;
    fc->state_start_ms = now;
    fc->accel_time_ms = 0;
    fc->rest_time_ms = 0;
    fc->below_peak_count = 0;
    fc->still_started = 0;
}

static void start_powered_ascent(FlightControl *fc, uint32_t now)
{
    enter_state(fc, POWERED_ASCENT, now);
    fc->peak_altitude_m = fc->altitude_m;
}

// Back to PAD_IDLE after a false launch. Arm status, command ids and the pad
// pressure stay, everything about the "flight" is forgotten.
static void reset_to_pad(FlightControl *fc, uint32_t now)
{
    FlightControl old = *fc;

    FlightControl_Init(fc);
    fc->armed = old.armed;
    fc->last_command_id = old.last_command_id;
    fc->last_command_result = old.last_command_result;
    fc->pad_pressure_pa = old.pad_pressure_pa;
    fc->altitude_m = old.altitude_m;
    fc->last_altitude_m = old.last_altitude_m;
    fc->rate_filtered_dps[0] = old.rate_filtered_dps[0];
    fc->rate_filtered_dps[1] = old.rate_filtered_dps[1];
    fc->last_time_ms = now;
}

static void update_altitude(FlightControl *fc, float pressure_pa)
{
    if (fc->pad_pressure_pa == 0.0f) {
        fc->pad_pressure_pa = pressure_pa;
    } else if (fc->state == PAD_IDLE && fc->accel_time_ms == 0) {
        // Follow slow weather changes on the pad. Frozen once the rocket is moving.
        fc->pad_pressure_pa += FC_PAD_PRESSURE_ALPHA * (pressure_pa - fc->pad_pressure_pa);
    }

    // Standard barometric formula
    fc->last_altitude_m = fc->altitude_m;
    fc->altitude_m = 44330.0f * (1.0f - powf(pressure_pa / fc->pad_pressure_pa, 0.190295f));

    // Two samples in a row have to be that high, so one pressure spike can't fake a peak
    float confirmed_m = fminf(fc->altitude_m, fc->last_altitude_m);
    if (fc->state != PAD_IDLE && confirmed_m > fc->peak_altitude_m) {
        fc->peak_altitude_m = confirmed_m;
    }
}

// Call only with a new barometer sample. Returns 1 once the altitude has stayed
// inside FC_STILL_BAND_M for FC_STILL_TIME_MS. A dead barometer never returns 1.
static int is_still(FlightControl *fc, uint32_t now)
{
    float low = fminf(fc->still_low_m, fc->altitude_m);
    float high = fmaxf(fc->still_high_m, fc->altitude_m);

    if (!fc->still_started || now - fc->still_last_ms > FC_BARO_MAX_GAP_MS
            || high - low > FC_STILL_BAND_M) {
        fc->still_started = 1;
        fc->still_start_ms = now;
        low = high = fc->altitude_m;
    }
    fc->still_low_m = low;
    fc->still_high_m = high;
    fc->still_last_ms = now;
    return now - fc->still_start_ms >= FC_STILL_TIME_MS;
}

// Adds up how long a condition has been true. A failed IMU reading adds nothing,
// so stale data can never cause a transition.
static int held_for(uint32_t *timer_ms, int imu_ok, int condition, uint32_t step_ms, uint32_t needed_ms)
{
    if (!imu_ok) {
        return 0;
    }
    *timer_ms = condition ? *timer_ms + step_ms : 0;
    return *timer_ms >= needed_ms;
}

void FlightControl_Update(FlightControl *fc, const FlightInputs *in)
{
    uint32_t now = in->time_ms;
    uint32_t step_ms = now - fc->last_time_ms;      // unsigned math survives tick wrap-around
    if (step_ms > MAX_STEP_MS) {
        step_ms = MAX_STEP_MS;
    }
    fc->last_time_ms = now;

    // the BMP581 measures 30 to 125 kPa, anything else is a bad reading
    int baro_new = in->baro_new && in->pressure_pa > 30000.0f && in->pressure_pa < 125000.0f;
    if (baro_new) {
        update_altitude(fc, in->pressure_pa);
    }

    // Too long without IMU data: what it said before the gap no longer counts
    fc->imu_gap_ms = in->imu_ok ? 0 : fc->imu_gap_ms + step_ms;
    if (fc->imu_gap_ms > FC_IMU_MAX_GAP_MS) {
        fc->accel_time_ms = 0;
        fc->rest_time_ms = 0;
    }

    // A bump can look like a launch. Until the rocket has really flown, keep watching
    // for the real one, otherwise a launch soon after a bump would not be steered.
    int never_flew = fc->peak_altitude_m <= FC_FALSE_LAUNCH_MAX_ALT_M;
    int thrust = in->accel_g[2] > FC_LAUNCH_ACCEL_G;

    switch (fc->state) {
    case PAD_IDLE:
        if (held_for(&fc->accel_time_ms, in->imu_ok, thrust, step_ms, FC_LAUNCH_TIME_MS)) {
            start_powered_ascent(fc, now);
        }
        break;

    case POWERED_ASCENT: {
        // The motor gives well over 1 g and coasting gives about 0 g, so a steady 1 g
        // means the rocket is on the ground or in someone's hands
        int at_rest = fabsf(in->accel_g[2] - 1.0f) < FC_REST_BAND_G;
        if (held_for(&fc->accel_time_ms, in->imu_ok, in->accel_g[2] < FC_BURNOUT_ACCEL_G,
                     step_ms, FC_BURNOUT_TIME_MS)
                || held_for(&fc->rest_time_ms, in->imu_ok, at_rest, step_ms, FC_REST_TIME_MS)
                || now - fc->state_start_ms >= FC_POWERED_MAX_MS) {
            enter_state(fc, UNPOWERED_ASCENT, now);
        }
        break;
    }

    case UNPOWERED_ASCENT:
        if (never_flew
                && held_for(&fc->accel_time_ms, in->imu_ok, thrust, step_ms, FC_LAUNCH_TIME_MS)) {
            start_powered_ascent(fc, now);
            break;
        }
        if (!baro_new) {
            break;
        }
        if (fc->altitude_m <= fc->peak_altitude_m - FC_APOGEE_DROP_M) {
            fc->below_peak_count++;
        } else {
            fc->below_peak_count = 0;
        }
        if (fc->below_peak_count >= FC_APOGEE_SAMPLES) {
            enter_state(fc, DESCENT, now);
        } else if (is_still(fc, now) && never_flew) {
            reset_to_pad(fc, now);      // it was a bump, not a launch
        }
        break;

    case DESCENT:
        if (never_flew
                && held_for(&fc->accel_time_ms, in->imu_ok, thrust, step_ms, FC_LAUNCH_TIME_MS)) {
            start_powered_ascent(fc, now);
            break;
        }
        if (baro_new && is_still(fc, now)) {
            if (never_flew) {
                reset_to_pad(fc, now);  // carried downstairs after a bump, for example
            } else {
                fc->landed = 1;
            }
        }
        break;
    }

    if (in->imu_ok) {
        // first-order low-pass on the gyro rate: alpha = dt / (RC + dt)
        float rc = 1.0f / (2.0f * 3.14159265f * FC_GYRO_FILTER_HZ);
        float alpha = in->dt_s / (rc + in->dt_s);
        for (int axis = 0; axis < 2; axis++) {
            fc->rate_filtered_dps[axis] += alpha * (in->gyro_dps[axis] - fc->rate_filtered_dps[axis]);
        }
        estimate_tilt(fc, in->gyro_dps, in->accel_g, in->dt_s);
    }

    static const float axis_sign[2] = { FC_PID_X_SIGN, FC_PID_Y_SIGN };

    for (int axis = 0; axis < 2; axis++) {
        if (fc->state != POWERED_ASCENT) {
            memset(&fc->pid[axis], 0, sizeof(fc->pid[axis]));   // also clears the integral
            fc->gimbal_deg[axis] = 0.0f;
        } else if (!in->imu_ok) {
            fc->gimbal_deg[axis] = 0.0f;    // no data: centre the motor, keep the integral
            fc->pid[axis].saturated = 0;
        } else {
            fc->gimbal_deg[axis] = axis_sign[axis] * PidAxis_Update(&fc->pid[axis],
                    fc->tilt_deg[axis], fc->rate_filtered_dps[axis], in->dt_s);
        }
    }
}
