/*
 * bno055.h - Bosch BNO055 IMU over I2C: yaw (heading) and yaw rate
 *
 * This file compiles even before I2C is set up in CubeMX:
 * until HAL_I2C_MODULE_ENABLED exists, every function is an empty stub that
 * reports "not OK" and returns 0, so the telemetry just sends 0.
 *
 * How it is set up:
 *   1. CubeMX: enable an I2C (e.g. I2C1), Fast Mode 400 kHz, pick its pins,
 *      regenerate. Wire BNO055 SDA/SCL/3V3/GND (pull-ups are on most boards).
 *   2. main.c, USER CODE BEGIN 2, BEFORE starting TIM6 (Init takes ~1 s):
 *          BNO055_Init(&hi2c1, IMU_I2C_ADDR, IMU_YAW_SIGN, IMU_RATE_SIGN);
 *      Address and signs depend on the robot, so they are set in chassis.h.
 *   3. main.c, in while(1):
 *          BNO055_Task();
 *   Telemetry (uart.c) already reads the getters below.
 *
 * Output convention (ROS style): yaw and yaw rate POSITIVE = turning LEFT (CCW
 * seen from above). Check it once: turn the robot left by hand; yaw must go up.
 * If not, flip IMU_YAW_SIGN / IMU_RATE_SIGN in chassis.h.
 */
#ifndef INC_BNO055_H_
#define INC_BNO055_H_

#include "main.h"
#include <stdint.h>

#define BNO055_PERIOD_MS   10           /* fused data updates at 100 Hz */

#ifdef HAL_I2C_MODULE_ENABLED
/* blocking, ~1 s, call once. addr_7bit: 0x28 or 0x29. Signs: +1 or -1 */
HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *hi2c, uint8_t addr_7bit,
                              int8_t yaw_sign, int8_t rate_sign);
#endif

void    BNO055_Task(void);              /* main loop: reads every BNO055_PERIOD_MS */
void    BNO055_ZeroYaw(void);           /* make the current heading = 0 (e.g. at match start) */
uint8_t BNO055_IsOk(void);              /* 1 = set up, in fusion mode and reading fine */
int16_t BNO055_GetYaw_cdeg(void);       /* yaw, 0.01 deg, -18000..+18000 */
int16_t BNO055_GetYawRate_ddps(void);   /* yaw rate, 0.1 deg/s */
uint8_t BNO055_GetCalib(void);          /* CALIB_STAT register: sys|gyr|acc|mag, 2 bits each, 3 = good */

#endif /* INC_BNO055_H_ */
