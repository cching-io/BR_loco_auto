/*
 * mechanism.c - Calls every mechanism and reports their states to the Jetson
 */
#include "mechanism.h"
#include "climb.h"
#include "chassis.h"
#include "uart.h"

HAL_StatusTypeDef Mechanism_Init(FDCAN_HandleTypeDef *hfdcan)
{
    return Climb_Init(hfdcan);
}

void Mechanism_Apply(const Cmd_t *c)
{
    Climb_Apply(c);
}

/* Slow driving while the robot is raised, and after move 3 until the rear wheels are
 * on the step: until then only the front and B3 wheels carry the robot. */
static void Limit_Speed(void)
{
    static uint8_t  clearing;
    static int32_t  start_mm;
    static uint16_t last_step;

    uint16_t step  = Climb_GetStep();
    int32_t  front = (Chassis_GetWheelPosMm(0) + Chassis_GetWheelPosMm(1)) / 2;

    if (step == CLIMB_UP_STEPS && last_step != CLIMB_UP_STEPS) {
        clearing = 1;
        start_mm = front;
    }
    if (step != CLIMB_UP_STEPS || front - start_mm >= CLIMB_CLEAR_MM) clearing = 0;
    last_step = step;

    Chassis_SetMaxCms((clearing || Climb_IsRaised()) ? CLIMB_DRIVE_CMS : CHASSIS_MAX_CMS);
}

void Mechanism_Update(uint32_t last_cmd_tick)
{
    Climb_Update(last_cmd_tick);
    Limit_Speed();

    Uart_SetMechState((uint16_t)((Climb_GetMechState() << MECH_CLIMB_SHIFT) |
                                 (Climb_GetStep() << MECH_CLIMB_STEP_SHIFT)));
}
