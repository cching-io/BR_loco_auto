/*
 * mechanism.c - Calls every mechanism and reports their states to the Jetson
 */
#include "mechanism.h"
#include "climb.h"
#include "uart.h"

HAL_StatusTypeDef Mechanism_Init(FDCAN_HandleTypeDef *hfdcan)
{
    return Climb_Init(hfdcan);
}

void Mechanism_Apply(const Cmd_t *c)
{
    Climb_Apply(c);
}

void Mechanism_Update(uint32_t last_cmd_tick)
{
    Climb_Update(last_cmd_tick);

    Uart_SetMechState((uint16_t)((Climb_GetMechState() << MECH_CLIMB_SHIFT) |
                                 (Climb_GetStep() << MECH_CLIMB_STEP_SHIFT)));
}
