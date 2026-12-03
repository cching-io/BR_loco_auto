/*
 * uart.h
 *
 *  Created on: Dec 3, 2026
 *      Author: User
 */

#ifndef INC_UART_H_
#define INC_UART_H_


#include "main.h"

void Uart_Init(UART_HandleTypeDef *huart);  // call once at startup
void Uart_Task(void);                       // call repeatedly in while(1)

#endif /* INC_UART_H_ */
