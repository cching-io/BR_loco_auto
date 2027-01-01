/*
 * climb.h - BR climbing: two Flipsky (VESC) motors, 12 moves, one at a time
 *
 * The moves and the motor control come from br-bldc-lifting. Each move ends by
 * position (motor counts), then both motors hold until the next move.
 *
 * Commands (climb bits in the command packet):
 *   step = last finished move + 1, GO = 1   run that move (or finish a paused one)
 *   any other step                          ignored, so a move can't be skipped
 *   GO = 0                                  stop and hold
 * GO must go back to 0 before every move. A lost or repeated packet can't start
 * a second move.
 *
 * Disarmed or link lost during a climb: both motors stop and HOLD. They stay
 * powered. Only a switch on the motor supply turns them off.
 *
 * WARNING: the motors are the only thing holding the robot. It falls if the
 * battery, an ESC or its CAN wire fails, or if the STM32 resets. Never reach under it.
 * After move 12 both motors let go: the robot must stand on its wheels by then.
 *
 * There are no limit switches. Position is counted from where the motors were
 * when move 1 started, so start with both fully down.
 *
 * CubeMX: FDCAN1 -> "Ext Filters Nbr" must be at least 1.
 * VESC Tool: IDs 1 and 2, CAN 1M, CAN_STATUS_1_2_3_4_5 at 50 Hz (see README 13).
 */
#ifndef INC_CLIMB_H_
#define INC_CLIMB_H_

#include "main.h"
#include "protocol.h"

/* ---------- settings ---------- */
#define CLIMB_TURNS             4.5f    // MOTOR turns per move (4:1 gearing: 1.125 output turns)
#define CLIMB_HOLD_ON_DISARM    1       // 1 = L1 or link lost: stop and hold. 0 = let go (the robot can fall)
#define CLIMB_BLUE_BUTTON       0       // 1 = TEST ONLY: the blue button runs the moves, and arming,
                                        //     the link and the ROS climb commands are ignored

#define CLIMB_ESC_1             1       // VESC IDs
#define CLIMB_ESC_2             2

/* ---------- motor (values tested in br-bldc-lifting) ---------- */
#define CLIMB_TICKS_PER_TURN    42      // 7 pole pairs x 6
#define CLIMB_ERPM              700     // 100 motor rpm = 70 ticks per second
#define CLIMB_BRAKE_MA          3000    // end of the last move, before letting go

/* ---------- safety ---------- */
#define CLIMB_LINK_TIMEOUT_MS   250     // no command packet for this long = link lost
#define CLIMB_FEEDBACK_MS       300     // ESC messages older than this = ESC silent
#define CLIMB_TRIP_MA           39000   // more than this for 100 ms: stop and hold
#define CLIMB_TRIP_NOW_MA       72000   // more than this: let go at once
#define CLIMB_VOLT_MIN_MV       12000
#define CLIMB_VOLT_MAX_MV       60000
#define CLIMB_TEMP_MAX_DC       700     // ESC temperature, 0.1 deg C
#define CLIMB_JUMP_TICKS        21      // count jumped this much, to about 0: the ESC restarted
#define CLIMB_JUMP_MAX_TICKS    126     // count jumped this much, to anywhere: don't trust it

#define CLIMB_STEPS             12

typedef enum { CS_OFF = 0, CS_MOVING, CS_BRAKING, CS_HOLDING } ClimbState_t;

typedef enum {
    CF_NONE = 0,
    CF_NOT_READY,       // start refused: ESC silent, turning, or bad voltage/temperature
    CF_SILENT,          // no messages from an ESC
    CF_LOST,            // an ESC restarted, position unknown: no more moves until an STM32 reset
    CF_SLOW,            // stalled
    CF_FAST,            // load ran away
    CF_BACKWARDS,
    CF_TIMEOUT,         // the move took too long
    CF_ELECTRICAL,      // current, voltage or ESC temperature
    CF_RELEASED         // very high current: motors off, no more moves until an STM32 reset
} ClimbFault_t;

HAL_StatusTypeDef Climb_Init(FDCAN_HandleTypeDef *hfdcan);  // before C620_Init()
void         Climb_Apply(const Cmd_t *c);                   // main loop: new command
void         Climb_Update(uint32_t last_cmd_tick);          // main loop: every pass

ClimbState_t Climb_GetState(void);
ClimbFault_t Climb_GetFault(void);                          // stays until the next move starts
uint16_t     Climb_GetMechState(void);                      // MECH_STATE_ value from protocol.h
uint16_t     Climb_GetStep(void);                           // last finished move, 0..12

#endif /* INC_CLIMB_H_ */
