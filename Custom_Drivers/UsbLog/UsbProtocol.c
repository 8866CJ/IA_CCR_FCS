#include "UsbProtocol.h"
#include <string.h>

// Reads "size" bytes, low byte first
static uint32_t get(const uint8_t *in, int size)
{
    uint32_t value = 0;

    for (int i = 0; i < size; i++) {
        value |= (uint32_t)in[i] << (8 * i);
    }
    return value;
}

// Writes "size" bytes of value, low byte first, and returns the next free position
static uint8_t *put(uint8_t *out, uint32_t value, int size)
{
    for (int i = 0; i < size; i++) {
        *out++ = (uint8_t)(value >> (8 * i));
    }
    return out;
}

static void put_header(uint8_t *frame, uint8_t type, uint8_t payload_size)
{
    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = type;
    frame[3] = payload_size;
}

// The CRC covers type, length and payload
static void put_crc(uint8_t *frame)
{
    uint32_t covered = frame[3] + 2;

    put(frame + 2 + covered, Radio_Crc16(frame + 2, covered), 2);
}

// Is there a good frame of this type and payload size at "frame"?
static int is_frame(const uint8_t *frame, uint8_t type, uint8_t payload_size)
{
    return frame[0] == 0xAA && frame[1] == 0x55 && frame[2] == type && frame[3] == payload_size
        && Radio_Crc16(frame + 2, payload_size + 2) == get(frame + 4 + payload_size, 2)
        && get(frame + 4, 2) == ROCKET_ID;
}

int UsbProtocol_ParseByte(UsbParser *parser, uint8_t byte, UsbRequest *request)
{
    static const uint8_t requests[][2] = {      // type, payload size
        { USB_MSG_INFO_REQUEST, 2 }, { USB_MSG_READ_REQUEST, 8 }, { USB_MSG_ERASE_REQUEST, 10 }
    };
    uint8_t *w = parser->window;

    // Like the radio commands: every time a byte comes in, see if a whole request ends
    // with it. Garbage or a broken frame can never make us miss the next good one.
    memmove(w, w + 1, USB_REQUEST_MAX_SIZE - 1);
    w[USB_REQUEST_MAX_SIZE - 1] = byte;

    for (int i = 0; i < 3; i++) {
        uint8_t type = requests[i][0];
        uint8_t size = requests[i][1];
        const uint8_t *frame = w + USB_REQUEST_MAX_SIZE - (size + 6);

        if (!is_frame(frame, type, size)) {
            continue;
        }
        request->type = type;
        if (type == USB_MSG_READ_REQUEST) {
            request->address = get(frame + 6, 4);
            request->count = (uint16_t)get(frame + 10, 2);
        } else if (type == USB_MSG_ERASE_REQUEST) {
            if (get(frame + 10, 4) != USB_ERASE_MAGIC) {
                return 0;
            }
            request->log_size = get(frame + 6, 4);
        }
        return 1;
    }
    return 0;
}

void UsbProtocol_EncodeInfo(const UsbInfo *info, uint8_t frame[USB_INFO_FRAME_SIZE])
{
    uint8_t *out = frame + 4;

    put_header(frame, USB_MSG_INFO, USB_INFO_FRAME_SIZE - 6);
    *out++ = info->reply;
    *out++ = info->state;
    *out++ = info->flags;
    *out++ = info->erase;
    out = put(out, info->log_size, 4);
    out = put(out, info->chip_size, 4);
    *out++ = info->progress;
    *out++ = info->version;
    for (int i = 0; i < 3; i++) {
        out = put(out, info->serial[i], 4);
    }
    put_crc(frame);
}

void UsbProtocol_FinishLogData(uint8_t frame[USB_DATA_FRAME_SIZE], uint32_t address, uint32_t count)
{
    put_header(frame, USB_MSG_LOG_DATA, USB_DATA_FRAME_SIZE - 6);
    put(frame + 4, address, 4);
    frame[8] = (uint8_t)count;
    memset(frame + USB_DATA_OFFSET + count, 0xFF, USB_LOG_PIECE - count);
    put_crc(frame);
}
