/*
 * c620.h - Drive 4 RoboMaster C620 ESCs (M3508 motors) on FDCAN, STM32G474
 *
 * ESC IDs 1-4 (set with the button on each C620)
 *   TX: one frame, ID 0x200, carries current commands for all 4 ESCs
 *   RX: each ESC replies on 0x200 + ESC ID  ->  0x201, 0x202, 0x203, 0x204
 *
 * Usage in main.c:
 *   MX_FDCAN1_Init();
 *   C620_Init(&hfdcan1);           // filter + interrupt + start
 *   HAL_TIM_Base_Start_IT(&htim6); // e.g. 1 kHz timer
 *
 *   void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
 *       if (htim->Instance == TIM6) {
 *           C620_SetCurrent(1, 1000);
 *           C620_SetCurrent(2, -1000);
 *           C620_SetCurrent(3, 0);
 *           C620_SetCurrent(4, 0);
 *           C620_SendCurrents();
 *       }
 *   }
 *
 * CubeMX: FDCAN1 -> "Std Filters Nbr" must be at least 1.
 */
#ifndef C620_H
#define C620_H

#include "main.h"   /* pulls in stm32g4xx_hal.h */

#define C620_NUM            4
#define C620_CURRENT_MAX    4000      /* +-16384 raw = +-20 A */
#define C620_TX_ID          0x200      /* commands for ESC IDs 1-4 */
#define C620_RX_ID_FIRST    0x201      /* feedback from ESC ID 1 */
#define C620_RX_ID_LAST     0x204      /* feedback from ESC ID 4 */

typedef struct {
    uint16_t angle;      /* rotor angle, 0..8191 = 0..360 deg */
    int16_t  speed_rpm;  /* rotor speed (divide by ~19.2 for output shaft) */
    int16_t  current;    /* actual torque current, raw */
    uint8_t  temp;       /* motor temperature, deg C */
} C620_Feedback_t;

extern volatile C620_Feedback_t c620_fb[C620_NUM];  /* index 0 = ESC ID 1 */

HAL_StatusTypeDef C620_Init(FDCAN_HandleTypeDef *hfdcan);
void              C620_SetCurrent(uint8_t esc_id, int32_t current); /* esc_id 1..4 */
HAL_StatusTypeDef C620_SendCurrents(void);

#endif /* C620_H */
