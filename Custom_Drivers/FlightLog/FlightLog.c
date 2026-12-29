#include "FlightLog.h"
#include <stddef.h>
#include <string.h>

int LogRing_Push(LogRing *ring, const FlightRecord *record)
{
    ring->records[(ring->oldest + ring->count) % LOG_RING_SIZE] = *record;
    if (ring->count < LOG_RING_SIZE) {
        ring->count++;
        return 0;
    }
    ring->oldest = (ring->oldest + 1) % LOG_RING_SIZE;
    return 1;
}

const FlightRecord *LogRing_Oldest(const LogRing *ring)
{
    return ring->count ? &ring->records[ring->oldest] : NULL;
}

void LogRing_Pop(LogRing *ring)
{
    if (ring->count) {
        ring->oldest = (ring->oldest + 1) % LOG_RING_SIZE;
        ring->count--;
    }
}

void FlightLog_MakeSettings(SettingsRecord *settings, uint32_t time_ms, uint16_t loop_ms)
{
    memset(settings, 0, sizeof(*settings));
    settings->type = RECORD_TYPE_SETTINGS;
    settings->version = FLIGHT_LOG_VERSION;
    settings->loop_ms = loop_ms;
    settings->time_ms = time_ms;
    strncpy(settings->software, SOFTWARE_VERSION, sizeof(settings->software) - 1);
    settings->kp = FC_PID_KP;
    settings->ki = FC_PID_KI;
    settings->kd = FC_PID_KD;
    settings->gimbal_limit_deg = FC_GIMBAL_LIMIT_DEG;
    settings->gyro_filter_hz = FC_GYRO_FILTER_HZ;
    settings->launch_accel_g = FC_LAUNCH_ACCEL_G;
    settings->burnout_accel_g = FC_BURNOUT_ACCEL_G;
    settings->apogee_drop_m = FC_APOGEE_DROP_M;
    settings->pid_sign[0] = FC_PID_X_SIGN;
    settings->pid_sign[1] = FC_PID_Y_SIGN;
    settings->imu_sign[0] = FC_IMU_X_SIGN;
    settings->imu_sign[1] = FC_IMU_Y_SIGN;
    settings->imu_sign[2] = FC_IMU_Z_SIGN;
    settings->imu_from[0] = FC_IMU_X_FROM;
    settings->imu_from[1] = FC_IMU_Y_FROM;
    settings->imu_from[2] = FC_IMU_Z_FROM;
    settings->orientation_placeholder = FC_ORIENTATION_IS_PLACEHOLDER;
}
