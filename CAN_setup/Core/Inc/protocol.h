/*
 * protocol.h
 *
 *  Created on: Dec 8, 2026
 *      Author: User
 */

#ifndef INC_PROTOCOL_H_
#define INC_PROTOCOL_H_

#include <stdint.h>

typedef struct {
    uint8_t  seq;
    int16_t  wheel_cms[4];   // FL, FR, RL, RR
    uint16_t flags;
} Cmd_t;

//------------------JETSON TO STM------------------------------------
#define CMD_HEADER 0x59
#define CMD_LENGTH 14
//offset values
#define CMD_OFS_SEQ     1
#define CMD_OFS_WHEELS  2   // 4 × int16, little-endian
#define CMD_OFS_FLAGS   10  // uint16
#define CMD_OFS_CRC     12  // CRC covers bytes 0..11

//masking
#define FLAG_ARMED   (1u << 0)
#define FLAG_X_EXT   (1u << 1)
#define FLAG_Y_EXT   (1u << 2)
#define FLAG_SKY     (1u << 3)
#define FLAG_MUSTIKA (1u << 4)
#define FLAG_SLOW    (1u << 7)   // slow mode: chassis limited to 2000 rpm

#define GROUND_SHIFT 5
#define LIFT_SHIFT 8
#define MASK_GROUND  (3u << GROUND_SHIFT)
#define MASK_LIFT    (3u << LIFT_SHIFT)

//climb (BR): the Jetson sends which move to run, 1..6. See climb.h
#define CLIMB_STEP_SHIFT 10
#define MASK_CLIMB_STEP  (0xFu << CLIMB_STEP_SHIFT)
#define FLAG_CLIMB_GO    (1u << 14)  // 0 = stop and hold, 1 = run that move
//spare bit 15

//state for ground
#define GROUND_STOP 0b00  //motor off
#define GROUND_UP 0b01
#define GROUND_DOWN 0b10
#define GROUND_HOLD 0b11  //motor hold

//state for lift
#define LIFT_STOP 0b00 //motor off
#define LIFT_UP 0b01
#define LIFT_DOWN 0b10
#define LIFT_HOLD 0b11 //motor hold

//--------------STM TO JETSON---------------------------------------
#define TLM_HEADER          0xA5
#define TLM_LENGTH          40
#define TLM_VERSION         3      // 3 = BR with the 6-move climb (2 = old 12 moves, TR uses 1)

#define TLM_OFS_VERSION     1      // uint8
#define TLM_OFS_SEQ         2      // uint8, STM32's own counter
#define TLM_OFS_ACK         3      // uint8, last command seq accepted
#define TLM_OFS_STATUS      4      // uint16, status flags
#define TLM_OFS_WHEEL_SPD   6      // 4 x int16, cm/s  (FL, FR, RL, RR)
#define TLM_OFS_WHEEL_POS   14     // 4 x int32, mm    (FL, FR, RL, RR)
#define TLM_OFS_YAW         30     // int16, 0.01 deg
#define TLM_OFS_YAW_RATE    32     // int16, 0.1 deg/s
#define TLM_OFS_MAX_TEMP    34     // uint8, deg C
#define TLM_OFS_MECH        35     // uint16, 2 bits per mechanism
#define TLM_OFS_BAD_COUNT   37     // uint8, rejected command packets
#define TLM_OFS_CRC         38     // uint16, CRC over bytes 0..37

/* status flag bits (TLM_OFS_STATUS) */
#define STATUS_ARMED        (1u << 0)
#define STATUS_FAULT        (1u << 1)
#define STATUS_CMD_TIMEOUT  (1u << 2)
#define STATUS_CAN_BUSOFF   (1u << 3)
#define STATUS_MOTOR1_OK    (1u << 4)
#define STATUS_MOTOR2_OK    (1u << 5)
#define STATUS_MOTOR3_OK    (1u << 6)
#define STATUS_MOTOR4_OK    (1u << 7)
#define STATUS_SLOW_MODE    (1u << 8)   // STM32 is applying the slow limit
#define STATUS_IMU_OK       (1u << 9)   // BNO055 initialised and reading
/* bits 10-15 spare */

/* mechanism state fields (TLM_OFS_MECH), 2 bits each */
#define MECH_X_EXT_SHIFT    0
#define MECH_Y_EXT_SHIFT    2
#define MECH_SKY_SHIFT      4
#define MECH_GROUND_SHIFT   6
#define MECH_MUSTIKA_SHIFT  8
#define MECH_CLIMB_SHIFT      10     // state of the climb motors (values below)
#define MECH_CLIMB_STEP_SHIFT 12     // 4 bits: last climb move that was finished, 0..6

/* mechanism state values */
#define MECH_STATE_OFF      0      // retracted / released / stopped
#define MECH_STATE_ON       1      // extended / gripped
#define MECH_STATE_MOVING   2
#define MECH_STATE_FAULT    3      // includes stall

#ifndef __CDT_PARSER__
_Static_assert(CMD_OFS_CRC + 2 == CMD_LENGTH, "command layout mismatch");
_Static_assert(TLM_OFS_CRC + 2 == TLM_LENGTH, "telemetry layout mismatch");
#endif

#endif /* INC_PROTOCOL_H_ */
