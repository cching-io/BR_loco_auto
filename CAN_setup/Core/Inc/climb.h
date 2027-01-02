/*
 * climb.h - BR climbing: two Flipsky (VESC) motors, 6 moves, one at a time
 *
 * ESC 1 = B2, the rear mecanum wheels. ESC 2 = B3, the middle passive wheels.
 * One 300 mm step: moves 1-3 go up, moves 4-6 come back down. The driver drives
 * between the moves; the table is at the top of climb.c.
 *
 * The motor control comes from br-bldc-lifting. Each move ends by position
 * (motor counts), then both motors hold until the next move.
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
 * After move 3 both keep holding: letting go would drop the rear wheels in front
 * of the step. After move 6 both let go: the robot stands on the floor by then.
 *
 * There are no limit switches. Position is counted from where the motors were
 * when move 1 started, so start with both lifts fully retracted.
 *
 * CubeMX: FDCAN1 -> "Ext Filters Nbr" must be at least 1.
 * VESC Tool: IDs 1 and 2, CAN 1M, CAN_STATUS_1_2_3_4_5 at 50 Hz (see README 13).
 */
#ifndef INC_CLIMB_H_
#define INC_CLIMB_H_

#include "main.h"
#include "protocol.h"

/* ---------- settings ---------- */
#define CLIMB_LIFT_MM           100.0f  // how far B2 and B3 extend. 100 = bench test, 300 = the real step
#define CLIMB_TRAVEL_MAX_MM     300.0f  // usable rack travel: MEASURE IT, stop to stop, with the pinion fully meshed
#define CLIMB_PINION_PCD_MM     59.397f // 14 teeth, normal module 3, helix 45 deg
#define CLIMB_GEAR              4.0f    // 20T -> 80T belt
#define CLIMB_HOLD_ON_DISARM    1       // 1 = L1 or link lost: stop and hold. 0 = let go (the robot can fall)
#define CLIMB_BLUE_BUTTON       0       // 1 = TEST ONLY: the blue button runs the moves, and arming,
                                        //     the link and the ROS climb commands are ignored

#define CLIMB_ESC_1             1       // VESC IDs
#define CLIMB_ESC_2             2

/* ---------- motor (values tested in br-bldc-lifting) ---------- */
#define CLIMB_TICKS_PER_TURN    42      // 7 pole pairs x 6
#define CLIMB_MM_PER_TICK       (3.14159265f * CLIMB_PINION_PCD_MM / (CLIMB_GEAR * CLIMB_TICKS_PER_TURN))   // 1.111
#define CLIMB_ERPM              700     // 100 motor rpm = 70 ticks per second = 78 mm/s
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
#define CLIMB_NEAR_TICKS        4       // closer to the target than this = already there
#define CLIMB_SLIP_TICKS        9       // a holding motor moved this much (10 mm): it slipped
#define CLIMB_RAISED_TICKS      9       // further out than this = the robot is raised

/* ---------- driving while climbing (used by mechanism.c) ---------- */
#define CLIMB_DRIVE_CMS         10.0f   // wheel speed limit while raised: the robot tips easily
#define CLIMB_CLEAR_MM          400     // after move 3: keep that limit until the front wheels have
                                        //     driven this far, so the rear wheels are on the step too

#define CLIMB_STEPS             6
#define CLIMB_UP_STEPS          3       // moves 1-3 go up, 4-6 come down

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
    CF_RELEASED,        // very high current: motors off, no more moves until an STM32 reset
    CF_SLIPPED          // a motor moved while it should hold. The next go drives it back
} ClimbFault_t;

HAL_StatusTypeDef Climb_Init(FDCAN_HandleTypeDef *hfdcan);  // before C620_Init()
void         Climb_Apply(const Cmd_t *c);                   // main loop: new command
void         Climb_Update(uint32_t last_cmd_tick);          // main loop: every pass

ClimbState_t Climb_GetState(void);
ClimbFault_t Climb_GetFault(void);                          // stays until the next move starts
uint16_t     Climb_GetMechState(void);                      // MECH_STATE_ value from protocol.h
uint16_t     Climb_GetStep(void);                           // last finished move, 0..6
uint8_t      Climb_IsRaised(void);                          // 1 = a lift is extended or moving

#endif /* INC_CLIMB_H_ */
