#include "RadioLink.h"

#define RX_SIZE     128     // must be a power of 2. Holds 11 ms of nonstop data

static UART_HandleTypeDef *radio_uart;
static uint8_t tx_frame[TELEMETRY_FRAME_SIZE];
static uint8_t rx_byte;
static CommandParser parser;

// Ring buffer: only the interrupt moves rx_head, only the main loop moves rx_tail
static volatile uint8_t rx_ring[RX_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

static void listen(void)
{
    // returns HAL_BUSY if already listening, which is fine
    HAL_UART_Receive_IT(radio_uart, &rx_byte, 1);
}

void RadioLink_Init(UART_HandleTypeDef *uart)
{
    radio_uart = uart;
    listen();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != radio_uart) {
        return;
    }
    uint16_t next = (rx_head + 1) & (RX_SIZE - 1);
    if (next != rx_tail) {          // full: drop the byte, the radio will repeat
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    listen();
}

// Overrun stops reception in the HAL, so clear the error and start again
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != radio_uart) {
        return;
    }
    __HAL_UART_CLEAR_OREFLAG(huart);    // also clears framing and noise flags
    listen();
}

int RadioLink_GetCommand(uint8_t *command_id, uint8_t *command)
{
    if (radio_uart == NULL) {
        return 0;
    }
    listen();       // safety net in case a restart was ever missed

    while (rx_tail != rx_head) {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1) & (RX_SIZE - 1);
        if (Radio_ParseByte(&parser, byte, command_id, command)) {
            return 1;
        }
    }
    return 0;
}

void RadioLink_SendTelemetry(const Telemetry *telemetry)
{
    if (radio_uart == NULL || radio_uart->gState != HAL_UART_STATE_READY) {
        return;
    }
    Radio_EncodeTelemetry(telemetry, tx_frame);
    HAL_UART_Transmit_IT(radio_uart, tx_frame, sizeof(tx_frame));
}
