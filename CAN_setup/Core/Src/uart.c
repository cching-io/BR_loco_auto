/*
 * uart.c
 *
 *  Created on: Dec 3, 2026
 *      Author: User
 */

#include "uart.h"
#include <string.h>

#define UART_PERIOD_MS 100

static UART_HandleTypeDef *comm_uart;   // which UART we use
static uint32_t last_tx;

static const char test_msg[] =
  "{\"v\":1,\"session\":0,\"live\":0,\"state\":0,\"ready\":1,\"stop_control\":1,\"fault\":0,\"bad\":0}\n";

void Uart_Init(UART_HandleTypeDef *huart)
{
    comm_uart = huart;
    last_tx   = HAL_GetTick();
}

void Uart_Task(void)
{
    if (HAL_GetTick() - last_tx >= TELEMETRY_PERIOD_MS) {
        last_tx = HAL_GetTick();
        HAL_UART_Transmit(comm_uart, (uint8_t *)test_msg, strlen(test_msg), 20);
    }
}
