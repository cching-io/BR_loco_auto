#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

#define command_id 0x200
#define motor_id 0x201
#define max_current 4000
#define min_current -4000
#define gear_ratio 36

typedef struct {
	int16_t target_current;
	uint16_t angle;
	int16_t speed_rpm;
	int16_t torque;
	uint32_t rx_count;
} M2006_t;

extern volatile M2006_t m2006_t;

void M2006_Init(FDCAN_HandleTypeDef *hfdcan);
void M2006_setcurrent(int16_t current);
HAL_StatusTypeDef M2006_Send(void);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);

#endif
