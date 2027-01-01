/*
 * uart.h - Jetson <-> STM32 binary link over UART with DMA
 *
 * Command   (Jetson -> STM32): 0x59, 14 bytes  (see protocol.h)
 * Telemetry (STM32 -> Jetson): 0xA5, 40 bytes  (see protocol.h)
 *
 * Usage in main.c:
 *   Uart_Init(&huart3);              // once, after MX_USART3_UART_Init()
 *   while (1) {
 *       Uart_Task();                 // every loop: parse RX, send telemetry
 *       Cmd_t c;
 *       if (Uart_GetCommand(&c)) { ...use c... }
 *   }
 */
#ifndef INC_UART_H_
#define INC_UART_H_

#include "main.h"
#include "protocol.h"

void     Uart_Init(UART_HandleTypeDef *huart);
void     Uart_Task(void);
uint8_t  Uart_GetCommand(Cmd_t *out);  // 1 = a new valid command was copied to *out
uint32_t Uart_LastCmdTick(void);       // HAL_GetTick() of the last valid command
void     Uart_SetMechState(uint16_t mech);  // mechanism status to send (MECH_ fields in protocol.h)

#endif /* INC_UART_H_ */
