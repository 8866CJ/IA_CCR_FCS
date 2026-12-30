#include "UsbLog.h"
#include "UsbProtocol.h"
#include "../FlightControl/FlightControl.h"
#include "../FlightLog/FlightLog.h"
#include "usbd_cdc_if.h"

#define RX_SIZE         256     // must be a power of 2. The laptop waits for answers, so this is plenty

static W25Q_Handle *flash;
static int flash_found;

// Ring buffer: only the USB interrupt moves rx_head, only the main loop moves rx_tail
static volatile uint8_t rx_ring[RX_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static UsbParser parser;

static uint8_t tx_frame[USB_DATA_FRAME_SIZE];   // stays put while USB sends it
static int reply_waiting;               // 1 = an info message with "reply" has to go out
static uint8_t reply;
static uint32_t read_address;           // next byte of a download
static uint32_t frames_left;            // data frames still to send

static uint8_t erase_state;             // USB_ERASE_...
static int erase_ended;                 // 1 until UsbLog_Service() has reported it
static uint32_t erase_block;            // 64 KB block being erased now, counting down to 0
static uint32_t blocks_total;
static uint32_t blocks_done;
static uint32_t block_start_ms;

void UsbLog_Init(W25Q_Handle *handle, int found)
{
    flash = handle;
    flash_found = found;
}

void UsbLog_Receive(const uint8_t *data, uint32_t length)
{
    for (uint32_t i = 0; i < length; i++) {
        uint16_t next = (rx_head + 1) & (RX_SIZE - 1);
        if (next == rx_tail) {
            return;                     // full: drop the rest, the laptop asks again
        }
        rx_ring[rx_head] = data[i];
        rx_head = next;
    }
}

int UsbLog_Erasing(void)
{
    return erase_state == USB_ERASE_RUNNING;
}

int UsbLog_ChipWorking(void)
{
    uint32_t id = 0;

    if (!flash_found) {
        return 0;
    }
    if (UsbLog_Erasing()) {
        return 1;                       // it can't be asked while it erases
    }
    return W25Q_ReadID(flash, &id) == HAL_OK && id == W25Q_EXPECTED_ID;
}

// =====================================================================
//  Erase
//  One 64 KB block at a time, from the end of the log back to address 0. The log is
//  always written pages followed by empty pages, even if the power goes off half way.
// =====================================================================

static void end_erase(uint8_t result)
{
    erase_state = result;
    erase_ended = 1;
}

static void start_block(void)
{
    block_start_ms = HAL_GetTick();
    if (W25Q_StartBlockErase(flash, erase_block * W25Q_BLOCK_SIZE) != HAL_OK) {
        end_erase(USB_ERASE_FAILED);
    }
}

static void start_erase(void)
{
    // The block the next entry would go in. If the log ends exactly on a block edge that
    // block should be empty, but after a power cut it may be only half erased, so do it too.
    erase_block = flash->next_log_address / W25Q_BLOCK_SIZE;
    if (erase_block >= W25Q_TOTAL_SIZE / W25Q_BLOCK_SIZE) {
        erase_block--;                  // chip completely full
    }
    blocks_total = erase_block + 1;
    blocks_done = 0;
    erase_state = USB_ERASE_RUNNING;
    frames_left = 0;
    start_block();
}

// A write protected chip ignores the erase command, so look at the start of the block
static int block_is_empty(void)
{
    uint8_t start[USB_LOG_PIECE];

    if (W25Q_ReadData(flash, erase_block * W25Q_BLOCK_SIZE, start, sizeof(start)) != HAL_OK) {
        return 0;
    }
    for (uint32_t i = 0; i < sizeof(start); i++) {
        if (start[i] != 0xFF) {
            return 0;
        }
    }
    return 1;
}

static void erase_step(int on_pad)
{
    int busy = 0;

    if (W25Q_IsBusy(flash, &busy) != HAL_OK) {
        end_erase(USB_ERASE_FAILED);
        return;
    }
    if (busy) {
        if (HAL_GetTick() - block_start_ms > W25Q_BLOCK_ERASE_TIMEOUT) {
            end_erase(USB_ERASE_FAILED);
        }
        return;
    }
    if (!block_is_empty()) {
        end_erase(USB_ERASE_FAILED);
        return;
    }
    flash->next_log_address = erase_block * W25Q_BLOCK_SIZE;   // the log now ends here
    blocks_done++;

    if (erase_block == 0) {
        end_erase(USB_ERASE_FINISHED);
    } else if (!on_pad) {
        end_erase(USB_ERASE_FAILED);    // launch! Stop here, logging carries on from this point
    } else {
        erase_block--;
        start_block();
    }
}

// =====================================================================
//  Requests and answers
// =====================================================================

static void answer(uint8_t what)
{
    reply = what;
    reply_waiting = 1;
}

static void handle_request(const UsbRequest *request, const UsbLogStatus *status)
{
    int on_pad = status->state == PAD_IDLE;

    if (!on_pad && !status->landed) {
        answer(USB_REPLY_NOT_ON_PAD);   // in flight: say no, do nothing else
    } else if (request->type == USB_MSG_INFO_REQUEST) {
        answer(USB_REPLY_INFO);
    } else if (!UsbLog_ChipWorking()) {
        answer(USB_REPLY_FLASH_PROBLEM);
    } else if (UsbLog_Erasing()) {
        answer(USB_REPLY_ERASE_RUNNING);
    } else if (request->type == USB_MSG_READ_REQUEST) {
        if (request->address < flash->next_log_address && request->count > 0) {
            read_address = request->address;
            frames_left = request->count;
        }
    } else if (!on_pad) {
        answer(USB_REPLY_NOT_ON_PAD);   // landed: download only
    } else if (status->armed) {
        answer(USB_REPLY_ARMED);
    } else if (request->log_size != flash->next_log_address) {
        answer(USB_REPLY_LOG_CHANGED);
    } else {
        start_erase();
        answer(UsbLog_Erasing() ? USB_REPLY_ERASE_STARTED : USB_REPLY_FLASH_PROBLEM);
    }
}

static void read_requests(const UsbLogStatus *status)
{
    UsbRequest request;
    uint16_t end = rx_head;     // only what has arrived by now, more can wait for the next call

    while (rx_tail != end) {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1) & (RX_SIZE - 1);
        if (UsbProtocol_ParseByte(&parser, byte, &request)) {
            handle_request(&request, status);
        }
    }
}

static void send_info(const UsbLogStatus *status)
{
    int on_ground = status->state == PAD_IDLE || status->landed;
    UsbInfo info = {0};

    info.reply = reply;
    info.state = status->state;
    info.flags = status->flags;
    info.erase = erase_state;
    info.log_size = flash->next_log_address;
    // in flight the chip is left alone, so just report what we found at startup
    info.chip_size = (on_ground ? UsbLog_ChipWorking() : flash_found) ? W25Q_TOTAL_SIZE : 0;
    if (erase_state == USB_ERASE_FINISHED) {
        info.progress = 100;
    } else if (erase_state != USB_ERASE_NONE) {
        info.progress = (uint8_t)(100 * blocks_done / blocks_total);
    }
    info.version = FLIGHT_LOG_VERSION;
    info.serial[0] = HAL_GetUIDw0();
    info.serial[1] = HAL_GetUIDw1();
    info.serial[2] = HAL_GetUIDw2();

    UsbProtocol_EncodeInfo(&info, tx_frame);
    if (CDC_Transmit_FS(tx_frame, USB_INFO_FRAME_SIZE) == USBD_OK) {
        reply_waiting = 0;
    }
}

static void send_log_data(void)
{
    if (read_address >= flash->next_log_address) {
        frames_left = 0;                // end of the log
        return;
    }
    uint32_t count = flash->next_log_address - read_address;
    if (count > USB_LOG_PIECE) {
        count = USB_LOG_PIECE;
    }
    if (W25Q_ReadData(flash, read_address, tx_frame + USB_DATA_OFFSET, count) != HAL_OK) {
        frames_left = 0;                // the laptop will ask again
        return;
    }
    UsbProtocol_FinishLogData(tx_frame, read_address, count);
    if (CDC_Transmit_FS(tx_frame, USB_DATA_FRAME_SIZE) == USBD_OK) {
        read_address += count;
        frames_left--;
    }
}

int UsbLog_Service(const UsbLogStatus *status)
{
    int on_ground = status->state == PAD_IDLE || status->landed;

    if (UsbLog_Erasing()) {
        erase_step(status->state == PAD_IDLE);
    }
    if (!on_ground) {
        frames_left = 0;                // a launch stops a download
    }
    // On the ground, answer only once the log is complete, so its size doesn't change
    // between a download and the erase that follows
    if (!on_ground || !status->log_waiting) {
        read_requests(status);
        // Nothing is waited for: if the last frame has not gone (the computer stopped
        // reading, or was unplugged) we just try again on a later call
        if (CDC_TxReady_FS()) {
            if (reply_waiting) {
                send_info(status);
            } else if (frames_left > 0) {
                send_log_data();
            }
        }
    }

    int ended = erase_ended;
    erase_ended = 0;
    return ended;
}
