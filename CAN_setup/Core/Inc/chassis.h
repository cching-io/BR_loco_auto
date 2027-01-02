/*
 * chassis.h - 4-wheel chassis: command -> wheel speeds, braking, position hold
 *
 * Wheel index i = 0..3 = FL, FR, RL, RR. Which ESC ID drives each wheel is
 * set by wheel_esc[] in chassis.c.
 *
 * States:
 *   STOPPING disarmed or motor lost   -> brake to 0 with every motor that still
 *            replies, then cut the current (at the latest after STOP_TIMEOUT_MS)
 *   KILLED   disarmed and stopped     -> 0 current, wheels turn freely
 *   DRIVING  any wheel target != 0    -> ramp (accel/decel) -> speed PID
 *   BRAKING  all targets 0, moving    -> fast decel ramp to 0 -> speed PID
 *   HOLDING  stopped for HOLD_DELAY   -> position PID -> speed PID
 *   FAULT    stopped after motor loss -> 0 current until disarmed
 * Link lost (no command for LINK_TIMEOUT_MS) = all targets 0 -> brake, then hold.
 * Speed limit: CHASSIS_MAX_CMS, or CHASSIS_SLOW_CMS when FLAG_SLOW is set, or less
 * if a mechanism asks for it with Chassis_SetMaxCms(); if a
 * command is faster, all 4 wheels are scaled down together (direction kept).
 *
 * Usage:
 *   Chassis_Init();                         // before starting TIM6
 *   TIM6 1 kHz callback: Chassis_Update1kHz();
 *   main loop:  if (Uart_GetCommand(&c)) Chassis_Apply(&c);
 *               Chassis_Task(Uart_LastCmdTick());
 */
#ifndef INC_CHASSIS_H_
#define INC_CHASSIS_H_

#include <stdint.h>
#include "protocol.h"

/* ---------- geometry (M3508 + 100 mm wheel) ----------
 * The ONLY place cm/s and rotor rpm are linked. The Jetson works in cm/s;
 * rpm exists only inside the STM32 (PID and motor feedback). */
#define WHEEL_DIAMETER_MM   100.0f
#define GEAR_RATIO          (3591.0f / 187.0f)                                  // 19.203
#define WHEEL_CIRC_CM       (3.14159265f * WHEEL_DIAMETER_MM / 10.0f)          // 31.42 cm
#define CMS_TO_ROTOR_RPM    (60.0f * GEAR_RATIO / WHEEL_CIRC_CM)               // 36.68
#define ROTOR_RPM_TO_CMS    (1.0f / CMS_TO_ROTOR_RPM)                          // 0.02727
#define MM_PER_TICK         (3.14159265f * WHEEL_DIAMETER_MM / (8192.0f * GEAR_RATIO))  // 0.001997

/* ---------- tuning ---------- */
#define CHASSIS_MAX_CMS     136.0f    // normal mode: wheel speed limit, cm/s  (= ~5000 rotor rpm)
#define CHASSIS_SLOW_CMS    54.0f     // slow mode (FLAG_SLOW set), cm/s       (= ~2000 rotor rpm)
#define ACCEL_STEP_RPM      10.0f     // rotor rpm per 1 ms when speeding up
#define DECEL_STEP_RPM      30.0f     // rotor rpm per 1 ms when slowing down (braking)
#define LINK_TIMEOUT_MS     250       // no new command for this long -> targets 0

#define STOP_TIMEOUT_MS     1000      // disarm / motor lost: cut the current after this, even if still moving

#define HOLD_SPEED_RPM      20.0f     // "stopped" if every wheel is slower than this
#define HOLD_DELAY_MS       100       // ...for this long -> start holding
#define HOLD_DEADBAND_TICKS 200       // ignore position error smaller than this (gear slack)

#define CHASSIS_CURRENT_MAX 4000      // motor current limit, ~4.9 A (C620 max is 16384 = 20 A)
#define SPEED_KP            10.0f
#define SPEED_KI            0.2f
#define SPEED_IMAX          2000.0f
#define POS_KP              0.05f     // rotor rpm per tick of position error
#define POS_OUT_MAX         500.0f    // max correction speed while holding (rotor rpm)

#define MOTOR_ONLINE_MS     50        // feedback newer than this = motor online

/* ---------- IMU mounting (passed to BNO055_Init in main.c) ---------- */
#define IMU_I2C_ADDR        0x29      // ADR pin high = 0x29, ADR pin low = 0x28
#define IMU_YAW_SIGN        (-1)      // chip heading grows clockwise -> negate for CCW-positive
#define IMU_RATE_SIGN       (+1)      // gyro Z is already CCW-positive when mounted flat, chip up

typedef enum { CH_KILLED = 0, CH_DRIVING, CH_BRAKING, CH_HOLDING, CH_FAULT, CH_STOPPING } ChassisState_t;

void    Chassis_Init(void);
void    Chassis_Apply(const Cmd_t *c);           // main loop: new command
void    Chassis_Task(uint32_t last_cmd_tick);    // main loop: link timeout check
void    Chassis_Update1kHz(void);                // TIM6 interrupt: control loop
void    Chassis_SetMaxCms(float cms);            // main loop: extra speed limit, CHASSIS_MAX_CMS = none

/* for telemetry (main loop) */
int16_t        Chassis_GetWheelCms(int i);       // measured, + = robot forward
int32_t        Chassis_GetWheelPosMm(int i);     // accumulated, + = forward
uint16_t       Chassis_GetStatus(void);          // STATUS_ bits from protocol.h
uint8_t        Chassis_GetMaxTemp(void);
ChassisState_t Chassis_GetState(void);

#endif /* INC_CHASSIS_H_ */
