/*
 * mechanism.h - All mechanisms in one place, so main.c only calls these three
 *
 * To add a mechanism: write its own file with Init, Apply and Update (like
 * climb.c), then add one line for it to each function in mechanism.c.
 */
#ifndef INC_MECHANISM_H_
#define INC_MECHANISM_H_

#include "main.h"
#include "protocol.h"

HAL_StatusTypeDef Mechanism_Init(FDCAN_HandleTypeDef *hfdcan);  // before C620_Init(), which starts CAN
void              Mechanism_Apply(const Cmd_t *c);              // main loop: new command
void              Mechanism_Update(uint32_t last_cmd_tick);     // main loop: every pass

#endif /* INC_MECHANISM_H_ */
