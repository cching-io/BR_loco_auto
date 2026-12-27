/*
 * c620.h - Drive 4 RoboMaster C620 ESCs (M3508 motors) on FDCAN, STM32G474
 *
 * ESC IDs 1-4 (set with the button on each C620)
 *   TX: one frame, ID 0x200, carries current commands for all 4 ESCs
 *   RX: each ESC replies on 0x200 + ESC ID  ->  0x201, 0x202, 0x203, 0x204
 *
 * CubeMX: FDCAN1 -> "Std Filters Nbr" must be at least 1.
 *         NVIC   -> FDCAN1 interrupt 0 enabled (RX and bus-off both use it).
 */
#ifndef C620_H
#define C620_H

#include "main.h"   /* pulls in stm32g4xx_hal.h */

#define C620_NUM            4
#define C620_CURRENT_MAX    4000       /* ~4.9 A test limit; hardware max is 16384 = 20 A */
#define C620_TX_ID          0x200      /* commands for ESC IDs 1-4 */
#define C620_RX_ID_FIRST    0x201      /* feedback from ESC ID 1 */
#define C620_RX_ID_LAST     0x204      /* feedback from ESC ID 4 */

/* bus-off recovery */
#define C620_BUSOFF_RETRY_MS        100   /* wait this long before each recovery attempt */
#define C620_BUSOFF_FAULT_COUNT     5     /* this many bus-offs...                       */
#define C620_BUSOFF_FAULT_WINDOW_MS 3000  /* ...within this time = wiring fault          */

typedef struct {
    uint16_t angle;         /* rotor angle, 0..8191 = 0..360 deg */
    int16_t  speed_rpm;     /* rotor speed (divide by ~19.2 for output shaft) */
    int16_t  current;       /* actual torque current, raw */
    uint8_t  temp;          /* motor temperature, deg C */
    int32_t  total_ticks;   /* accumulated rotor angle, 8192 ticks per rotor turn */
    uint32_t last_rx_tick;  /* HAL_GetTick() of the last feedback frame */
} C620_Feedback_t;

extern volatile C620_Feedback_t c620_fb[C620_NUM];  /* index 0 = ESC ID 1 */

HAL_StatusTypeDef C620_Init(FDCAN_HandleTypeDef *hfdcan);
void              C620_SetCurrent(uint8_t esc_id, int32_t current); /* esc_id 1..4 */
HAL_StatusTypeDef C620_SendCurrents(void);

void              C620_Task(void);          /* main loop: bus-off detection + recovery */
uint8_t           C620_IsBusOff(void);      /* 1 while the controller is bus-off */
uint8_t           C620_BusOffFault(void);   /* 1 if bus-off keeps repeating */
uint16_t          C620_BusOffCount(void);   /* total bus-off events since start */

#endif /* C620_H */
