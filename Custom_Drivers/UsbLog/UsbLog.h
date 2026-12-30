#pragma once

/*
 * UsbLog.h
 * Download and erase the flight log with a USB cable. The laptop asks, we answer
 * (the messages are in UsbProtocol.h). Never waits for anything.
 *
 * Setup needed (CubeMX / .ioc):
 *    USB_OTG_FS as Device Only (PA11 = D-, PA12 = D+, no VBUS sensing), USB_DEVICE with the
 *    CDC (virtual COM port) class, and OTG_FS interrupt priority below USART2's.
 *    USB_DEVICE/App/usbd_cdc_if.c passes received bytes to UsbLog_Receive().
 *
 * Only does anything on the pad or after landing. In flight every request is refused.
 */

#include "../W25Q128JVSIQ/W25Q128JVSIQ.h"
#include <stdint.h>

// What main.c knows that we need
typedef struct {
    uint8_t state;          // flight state (FlightState)
    uint8_t flags;          // same bits as the telemetry flags
    int landed;
    int armed;
    int log_waiting;        // 1 = records in RAM still have to be written to flash
} UsbLogStatus;

// flash_found: 1 if W25Q_Init() worked. A full chip was still found.
void UsbLog_Init(W25Q_Handle *flash, int flash_found);

// Bytes from the computer. Called from the USB interrupt, only stores them.
void UsbLog_Receive(const uint8_t *data, uint32_t length);

// Does the work, a little at a time: at most one short flash read and one USB frame per call.
// Returns 1 when an erase has just ended (also a stopped or failed one): the end of the
// log has moved.
int UsbLog_Service(const UsbLogStatus *status);

// 1 if the chip was found at startup and still answers (a full chip counts as working)
int UsbLog_ChipWorking(void);

// 1 while an erase is running. Nothing else may use the flash chip then.
int UsbLog_Erasing(void);
