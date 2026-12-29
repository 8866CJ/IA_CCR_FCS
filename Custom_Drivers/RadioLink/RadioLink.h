#pragma once

/*
 * RadioLink.h
 * The UART connection to the Heltec radio board. Never blocks.
 *
 * Setup needed (CubeMX / .ioc):
 *    USART2, Asynchronous, 115200 8N1, PA2 = TX, PA3 = RX,
 *    with the "USART2 global interrupt" turned on in the NVIC tab.
 *
 * This file defines HAL_UART_RxCpltCallback and HAL_UART_ErrorCallback. If another
 * UART is added later, extend those two functions here.
 */

#include "main.h"
#include "RadioProtocol.h"

#ifndef HAL_UART_MODULE_ENABLED
#error "UART is not enabled. Turn on USART2 in CubeMX (see the setup notes at the top of RadioLink.h)"
#endif

// Starts listening
void RadioLink_Init(UART_HandleTypeDef *uart);

// Returns 1 and fills in the command if a complete one has arrived. Call until it returns 0.
int RadioLink_GetCommand(uint8_t *command_id, uint8_t *command);

// Sends in the background. If the last frame is still going out, this one is skipped.
void RadioLink_SendTelemetry(const Telemetry *telemetry);
