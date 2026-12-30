#pragma once

/*
 * UsbProtocol.h
 * The messages for downloading and erasing the flight log over USB: "Flight log over USB"
 * in PROTOCOL.md (ground-station-code repo). No HAL code in here, so it can be tested on a PC.
 */

#include "../RadioLink/RadioProtocol.h"     // Radio_Crc16 and ROCKET_ID, USB frames use them too
#include <stdint.h>

#define USB_MSG_INFO_REQUEST    0x10
#define USB_MSG_INFO            0x11
#define USB_MSG_READ_REQUEST    0x12
#define USB_MSG_LOG_DATA        0x13
#define USB_MSG_ERASE_REQUEST   0x14

// Reply numbers in an info message
#define USB_REPLY_INFO              0
#define USB_REPLY_ERASE_STARTED     1
#define USB_REPLY_NOT_ON_PAD        2
#define USB_REPLY_ARMED             3
#define USB_REPLY_LOG_CHANGED       4
#define USB_REPLY_FLASH_PROBLEM     5
#define USB_REPLY_ERASE_RUNNING     6

// Erase numbers in an info message
#define USB_ERASE_NONE              0
#define USB_ERASE_RUNNING           1
#define USB_ERASE_FINISHED          2
#define USB_ERASE_FAILED            3

#define USB_ERASE_MAGIC         0x53415245UL    // "ERAS"

#define USB_REQUEST_MAX_SIZE    16      // the erase request, the longest one
#define USB_INFO_FRAME_SIZE     32      // 2 sync + type + length + 26 payload + 2 CRC
#define USB_LOG_PIECE           240     // log bytes in one data frame
#define USB_DATA_OFFSET         9       // where they start in the frame
#define USB_DATA_FRAME_SIZE     (USB_DATA_OFFSET + USB_LOG_PIECE + 2)

// A request from the laptop. Only the fields that belong to its type mean anything.
typedef struct {
    uint8_t type;
    uint32_t address;       // read: first byte wanted
    uint16_t count;         // read: number of data frames
    uint32_t log_size;      // erase: size of the log the laptop downloaded
} UsbRequest;

typedef struct {
    uint8_t reply;
    uint8_t state;
    uint8_t flags;
    uint8_t erase;
    uint32_t log_size;
    uint32_t chip_size;
    uint8_t progress;
    uint8_t version;
    uint32_t serial[3];
} UsbInfo;

// Keeps the last bytes received
typedef struct {
    uint8_t window[USB_REQUEST_MAX_SIZE];
} UsbParser;

// Feed every received byte in. Returns 1 when that byte completes a good request
// for this rocket.
int UsbProtocol_ParseByte(UsbParser *parser, uint8_t byte, UsbRequest *request);

void UsbProtocol_EncodeInfo(const UsbInfo *info, uint8_t frame[USB_INFO_FRAME_SIZE]);

// Completes a log data frame. Put the "count" log bytes (1 to 240) at
// frame + USB_DATA_OFFSET first.
void UsbProtocol_FinishLogData(uint8_t frame[USB_DATA_FRAME_SIZE], uint32_t address, uint32_t count);
