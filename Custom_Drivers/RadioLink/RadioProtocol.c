#include "RadioProtocol.h"
#include <math.h>
#include <string.h>

#define MESSAGE_TELEMETRY   0x01
#define MESSAGE_COMMAND     0x02

uint16_t Radio_Crc16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFF;

    for (uint32_t i = 0; i < length; i++) {
        crc ^= (uint16_t)(data[i] << 8);
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// Writes "size" bytes of value, low byte first, and returns the next free position
static uint8_t *put(uint8_t *out, uint32_t value, int size)
{
    for (int i = 0; i < size; i++) {
        *out++ = (uint8_t)(value >> (8 * i));
    }
    return out;
}

// Scales to an integer, holding at the limit instead of wrapping around
static int32_t scaled(float value, float scale, float low, float high)
{
    float result = value * scale;

    if (isnan(result)) {
        return 0;
    }
    if (result < low) {
        result = low;
    }
    if (result > high) {
        result = high;
    }
    return (int32_t)lroundf(result);
}

static uint8_t *put_int16(uint8_t *out, float value, float scale)
{
    return put(out, (uint32_t)scaled(value, scale, -32768.0f, 32767.0f), 2);
}

void Radio_EncodeTelemetry(const Telemetry *t, uint8_t frame[TELEMETRY_FRAME_SIZE])
{
    uint8_t *out = frame;

    *out++ = 0xAA;
    *out++ = 0x55;
    *out++ = MESSAGE_TELEMETRY;
    *out++ = TELEMETRY_FRAME_SIZE - 6;
    out = put(out, t->sequence, 2);
    out = put(out, t->time_ms, 4);
    *out++ = t->state;
    *out++ = t->flags;
    for (int i = 0; i < 3; i++) {
        out = put_int16(out, t->accel_g[i], 1000.0f);
    }
    for (int i = 0; i < 3; i++) {
        out = put_int16(out, t->gyro_dps[i], 10.0f);
    }
    out = put(out, (uint32_t)scaled(t->altitude_m, 100.0f, -2.0e9f, 2.0e9f), 4);
    out = put(out, (uint32_t)scaled(t->pressure_pa, 1.0f, 0.0f, 2.0e9f), 4);
    out = put_int16(out, t->temperature_c, 100.0f);
    for (int i = 0; i < 2; i++) {
        out = put_int16(out, t->tilt_deg[i], 100.0f);
    }
    for (int i = 0; i < 2; i++) {
        out = put_int16(out, t->gimbal_deg[i], 100.0f);
    }
    *out++ = t->command_id;
    *out++ = t->command_result;
    put(out, Radio_Crc16(frame + 2, TELEMETRY_FRAME_SIZE - 4), 2);
}

int Radio_ParseByte(CommandParser *parser, uint8_t byte, uint8_t *command_id, uint8_t *command)
{
    uint8_t *w = parser->window;

    // A command frame is always 10 bytes, so just check the last 10 received every
    // time. Garbage or a broken frame can never make us miss the next good one.
    memmove(w, w + 1, COMMAND_FRAME_SIZE - 1);
    w[COMMAND_FRAME_SIZE - 1] = byte;

    if (w[0] != 0xAA || w[1] != 0x55 || w[2] != MESSAGE_COMMAND || w[3] != 4) {
        return 0;
    }
    if (Radio_Crc16(w + 2, 6) != (uint16_t)(w[8] | (w[9] << 8))) {
        return 0;
    }
    if ((w[4] | (w[5] << 8)) != ROCKET_ID) {
        return 0;
    }
    *command_id = w[6];
    *command = w[7];
    return 1;
}
