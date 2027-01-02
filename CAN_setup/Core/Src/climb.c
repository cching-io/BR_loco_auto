/*
 * climb.c - BR climbing: two Flipsky (VESC) motors, 6 moves, one at a time
 *
 * PART 1: ESC messages over CAN    PART 2: the moves and their safety
 */
#include "climb.h"

/* ---------- the 6 moves ----------
 * Where each motor ends: 1 = extended by CLIMB_LIFT_MM, 0 = retracted.
 * A motor that is already there holds during that move. */
static const int8_t MOVES[CLIMB_STEPS][2] = {
    /* B2 rear  B3 middle         before this move, the driver has... */
    {  1,       1 },    /* 1  both out: robot goes up     stopped in front of the step */
    {  1,       0 },    /* 2  B3 in                       driven the front wheels onto the step */
    {  0,       0 },    /* 3  B2 in, both hold            driven the B3 wheels onto the step */

    {  1,       0 },    /* 4  B2 out to the floor         backed the rear wheels past the edge */
    {  1,       1 },    /* 5  B3 out to the floor         backed the B3 wheels past the edge */
    {  0,       0 },    /* 6  both in: robot goes down,   backed the front wheels past the edge
                              then both let go */
};
#define STROKE_TICKS    ((int32_t)(CLIMB_LIFT_MM / CLIMB_MM_PER_TICK + 0.5f))   /* 100 mm = 90, 300 mm = 270 */
_Static_assert(CLIMB_LIFT_MM <= CLIMB_TRAVEL_MAX_MM, "the lift would run off the end of its rack");
#define TICKS_PER_S     (CLIMB_ERPM / 10)       /* erpm / 60 x 6 ticks */

static const uint8_t ESC_ID[2] = { CLIMB_ESC_1, CLIMB_ESC_2 };

/* ==========================================================================
 * PART 1: ESC messages over CAN
 *
 * VESC messages (firmware 5.02): 29-bit ID = (message << 8) | ESC ID.
 *   RX: own 29-bit filter -> RX FIFO1 (c620.c uses FIFO0).
 *   TX: a frame is only queued when the TX FIFO is empty, one at a time, so
 *       there is always room for the C620 frame every 1 ms.
 * ========================================================================== */
#define MSG_CURRENT         1       /* int32 mA */
#define MSG_BRAKE           2       /* int32 mA */
#define MSG_RPM             3       /* int32 electrical rpm */
#define MSG_POSITION        4       /* int32 rotor angle, degrees x 1000000 */
#define MSG_STATUS_1        9       /* speed, current */
#define MSG_STATUS_4        16      /* temperature, rotor angle */
#define MSG_STATUS_5        27      /* tachometer, input voltage */

#define TX_TIMEOUT_MS       20      /* never send an old command late */

typedef struct {
    int32_t  erpm;
    int32_t  current_mA;
    int32_t  temp_dC;
    int32_t  angle_mdeg;            /* 0..360000, one electrical turn */
    int32_t  tach;                  /* position, ticks */
    int32_t  voltage_mV;
    uint32_t tick[3];               /* HAL_GetTick() of the last status 1, 4, 5 */
    uint8_t  seen;                  /* bits 0-2: that status has arrived */
    uint8_t  jumped;                /* 1 = the tachometer jumped: the ESC restarted */
} Esc_t;

static volatile Esc_t esc_rx[2];    /* written by the interrupt */
static Esc_t esc[2];                /* copy used by the control code */

static FDCAN_HandleTypeDef *esc_can;
static uint32_t tx_buffer;          /* frame that is in the hardware now, 0 = none */
static uint32_t tx_tick;

static int32_t get_i32(const uint8_t *p)
{
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]);
}

static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static int32_t abs32(int32_t v) { return v < 0 ? -v : v; }

static HAL_StatusTypeDef Esc_Init(FDCAN_HandleTypeDef *hfdcan)
{
    esc_can = hfdcan;

    /* accept 29-bit IDs whose low byte is 0..3, into RX FIFO1; checked again below */
    FDCAN_FilterTypeDef f = {0};
    f.IdType       = FDCAN_EXTENDED_ID;
    f.FilterIndex  = 0;
    f.FilterType   = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    f.FilterID1    = 0x00;
    f.FilterID2    = 0xFC;
    if (HAL_FDCAN_ConfigFilter(hfdcan, &f) != HAL_OK) return HAL_ERROR;

    return HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
}

/* ---------- RX interrupt (HAL calls this automatically) ----------
 * Only one HAL_FDCAN_RxFifo1Callback may exist in the whole project.
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0) return;

    FDCAN_RxHeaderTypeDef rh;
    uint8_t d[8];

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) > 0) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &rh, d) != HAL_OK) break;
        if (rh.IdType != FDCAN_EXTENDED_ID) continue;

        uint32_t id = rh.Identifier & 0xFF, msg = rh.Identifier >> 8;
        int i = (id == ESC_ID[0]) ? 0 : (id == ESC_ID[1]) ? 1 : -1;
        if (i < 0) continue;
        volatile Esc_t *e = &esc_rx[i];

        if (msg == MSG_STATUS_1 && rh.DataLength == FDCAN_DLC_BYTES_8) {
            e->erpm       = get_i32(&d[0]);
            e->current_mA = get_i16(&d[4]) * 100;
            e->tick[0]    = HAL_GetTick();
            e->seen      |= 1;
        } else if (msg == MSG_STATUS_4 && rh.DataLength == FDCAN_DLC_BYTES_8) {
            int32_t a = get_i16(&d[6]) * 20;            /* 0.02 deg -> 0.001 deg */
            e->temp_dC    = get_i16(&d[0]);
            e->angle_mdeg = (a < 0) ? a + 360000 : a;
            e->tick[1]    = HAL_GetTick();
            e->seen      |= 2;
        } else if (msg == MSG_STATUS_5 &&
                   (rh.DataLength == FDCAN_DLC_BYTES_6 || rh.DataLength == FDCAN_DLC_BYTES_8)) {
            int32_t tach = get_i32(&d[0]);
            int32_t jump = abs32(tach - e->tach);
            /* A restarted ESC counts from 0 again. A motor that kept turning while
             * messages were missing also jumps, but less, and that count is still right. */
            if ((e->seen & 4) && jump > CLIMB_JUMP_TICKS &&
                (abs32(tach) <= CLIMB_JUMP_TICKS || jump > CLIMB_JUMP_MAX_TICKS)) e->jumped = 1;
            e->tach       = tach;
            e->voltage_mV = (uint16_t)get_i16(&d[4]) * 100;
            e->tick[2]    = HAL_GetTick();
            e->seen      |= 4;
        }
    }
}

static void Esc_Copy(void)
{
    __disable_irq();
    esc[0] = esc_rx[0];
    esc[1] = esc_rx[1];
    __enable_irq();
}

/* Signed difference: the CAN interrupt may be newer than our reading of the clock */
static int Esc_Fresh(int i, uint32_t now)
{
    if (esc[i].seen != 7) return 0;
    for (int m = 0; m < 3; m++)
        if ((int32_t)(now - esc[i].tick[m]) > CLIMB_FEEDBACK_MS) return 0;
    return 1;
}

/* Returns 1 if the frame was given to the hardware, 0 = try again on the next pass */
static int Esc_Send(int i, uint32_t msg, int32_t value)
{
    if (tx_buffer && HAL_FDCAN_IsTxBufferMessagePending(esc_can, tx_buffer)) {
        if (HAL_GetTick() - tx_tick >= TX_TIMEOUT_MS) HAL_FDCAN_AbortTxRequest(esc_can, tx_buffer);
        return 0;
    }
    tx_buffer = 0;

    uint32_t v = (uint32_t)value;
    uint8_t d[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };

    FDCAN_TxHeaderTypeDef h = {0};
    h.Identifier          = (msg << 8) | ESC_ID[i];
    h.IdType              = FDCAN_EXTENDED_ID;
    h.TxFrameType         = FDCAN_DATA_FRAME;
    h.DataLength          = FDCAN_DLC_BYTES_4;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch       = FDCAN_BRS_OFF;
    h.FDFormat            = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;

    /* The 1 kHz interrupt also adds frames (C620), so it must not run in between */
    __disable_irq();
    if (HAL_FDCAN_GetTxFifoFreeLevel(esc_can) == 3 &&       /* 3 = all free on the G4 */
        HAL_FDCAN_AddMessageToTxFifoQ(esc_can, &h, d) == HAL_OK)
        tx_buffer = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(esc_can);
    __enable_irq();

    tx_tick = HAL_GetTick();
    return tx_buffer != 0;
}

/* ==========================================================================
 * PART 2: The moves and their safety
 * ========================================================================== */
#define SEND_MS             5       /* one command every 5 ms, ESC 1 and 2 in turn */
#define STILL_ERPM          100
#define STARTUP_MS          1500    /* no speed check this soon after a start */
#define SPEED_MARGIN_ERPM   300
#define SLOW_MS             300     /* too slow for this long = stalled */
#define BACKWARDS_TICKS     6
#define SETTLE_MS           100     /* last move: both still for this long -> let go */
#define SETTLE_MAX_MS       3000
#define ZERO_ROUNDS         6       /* letting go: three "0 current" frames for each ESC */

typedef struct {
    int32_t  zero;                  /* tachometer when move 1 started */
    int32_t  target, from;          /* ticks from zero */
    int8_t   dir;                   /* +1, -1, or 0 = holds during this move */
    uint8_t  arrived;
    int32_t  hold_mdeg;             /* rotor angle to hold */
    int32_t  hold_tick;             /* position when it started holding, to notice a slip */
    uint32_t slow_since, over_since;/* 0 = not now */
} Motor_t;

static Motor_t      motor[2];
static ClimbState_t state = CS_OFF;
static ClimbFault_t fault = CF_NONE;
static uint8_t      done;           /* last finished move, 0..6 */
static uint8_t      finished;       /* 1 = holding after a finished move, 0 = it was paused or slipped */
static uint8_t      locked;         /* 1 = position lost or released: no more moves */
static uint32_t     move_start, move_limit, still_since;

#if !CLIMB_BLUE_BUTTON
static uint8_t      armed;
static uint8_t      go_ready;       /* 1 = GO was 0 since the last move, so GO = 1 may start one */
#endif
static uint8_t      zero_rounds, next_esc;
static uint32_t     next_send;

static int32_t Position(int i) { return esc[i].tach - motor[i].zero; }

/* Holding between two Hall sectors makes the motor hunt, so hold at the nearest
 * sector centre (from the ESC calibration in br-bldc-lifting). */
static int32_t Hall_Hold(int i)
{
    static const int32_t centre[2][6] = {
        { 12600, 77400, 129600, 189000, 257400, 311400 },
        { 12600, 77400, 131400, 192600, 257400, 313200 },
    };
    int32_t best = centre[i][0], best_err = 360000;
    for (int k = 0; k < 6; k++) {
        int32_t err = abs32(esc[i].angle_mdeg - centre[i][k]);
        if (err > 180000) err = 360000 - err;
        if (err < best_err) {
            best_err = err;
            best     = centre[i][k];
        }
    }
    return best;
}

/* This motor holds from now on, where it is */
static void Hold_Motor(int i)
{
    motor[i].arrived   = 1;
    motor[i].hold_mdeg = Hall_Hold(i);
    motor[i].hold_tick = Position(i);
}

/* Stop where we are. A motor that was already holding keeps its angle. */
static void Hold_Here(void)
{
    for (int i = 0; i < 2; i++)
        if (!motor[i].arrived || state == CS_BRAKING) Hold_Motor(i);
    state = CS_HOLDING;
}

static void Let_Go(void)
{
    state       = CS_OFF;
    zero_rounds = ZERO_ROUNDS;
}

static void Pause(void)
{
    if (state == CS_MOVING || state == CS_BRAKING) Hold_Here();
}

static int Electrical_Ok(int i)
{
    return esc[i].voltage_mV >= CLIMB_VOLT_MIN_MV && esc[i].voltage_mV <= CLIMB_VOLT_MAX_MV &&
           esc[i].temp_dC <= CLIMB_TEMP_MAX_DC;
}

/* Run move done + 1, or finish it if it was paused */
static void Start_Move(uint32_t now)
{
    if (locked || done >= CLIMB_STEPS || state == CS_MOVING || state == CS_BRAKING || zero_rounds) return;

    for (int i = 0; i < 2; i++) {
        if (!Esc_Fresh(i, now) || !Electrical_Ok(i) ||
            (state == CS_OFF && abs32(esc[i].erpm) > STILL_ERPM)) {
            fault = CF_NOT_READY;
            return;
        }
    }

    if (state == CS_OFF) {                              /* move 1: this is the zero position */
        for (int i = 0; i < 2; i++) {
            motor[i].zero    = esc[i].tach;
            esc_rx[i].jumped = esc[i].jumped = 0;
        }
    }

    int32_t farthest = 0;
    for (int i = 0; i < 2; i++) {
        Motor_t *m = &motor[i];
        int32_t to = MOVES[done][i] * STROKE_TICKS;

        /* From the real position, so a paused or slipped motor still ends at the right place */
        m->target     = to;
        m->from       = Position(i);
        m->dir        = (to - m->from > CLIMB_NEAR_TICKS) ? 1 : (m->from - to > CLIMB_NEAR_TICKS) ? -1 : 0;
        m->slow_since = m->over_since = 0;
        if (m->dir) m->arrived = 0;
        else if (state == CS_OFF || !m->arrived) Hold_Motor(i);
        if (abs32(to - m->from) > farthest) farthest = abs32(to - m->from);
    }
    move_limit  = (uint32_t)farthest * 1000U / TICKS_PER_S * 2U + 3000U;    /* twice the time + 3 s */
    move_start  = now;
    still_since = 0;
    finished    = 0;
    fault       = CF_NONE;
    state       = CS_MOVING;
}

/* Something is wrong, but letting go would drop the robot: stop and hold */
static void Stop_Fault(ClimbFault_t f)
{
    fault = f;
    Pause();
}

static void Check_Motor(int i, uint32_t now)
{
    Motor_t *m = &motor[i];
    int32_t amps = abs32(esc[i].current_mA);

    if (amps > CLIMB_TRIP_NOW_MA) {                     /* the ESC's own limit has failed */
        fault  = CF_RELEASED;
        locked = 1;
        Let_Go();
        return;
    }
    if (esc[i].jumped) {
        locked = 1;
        Stop_Fault(CF_LOST);
        return;
    }
    if (!Esc_Fresh(i, now)) {
        Stop_Fault(CF_SILENT);
        return;
    }

    if (amps <= CLIMB_TRIP_MA)  m->over_since = 0;
    else if (!m->over_since)    m->over_since = now;
    if (!Electrical_Ok(i) || (m->over_since && now - m->over_since >= 100)) {
        Stop_Fault(CF_ELECTRICAL);
        return;
    }

    /* Not while braking: the last move lets go anyway */
    if (m->arrived && state != CS_BRAKING && abs32(Position(i) - m->hold_tick) > CLIMB_SLIP_TICKS) {
        if (finished) {                                 /* only once: the next go repeats this move */
            finished = 0;                               /* and drives the motor back */
            done--;
        }
        Stop_Fault(fault ? fault : CF_SLIPPED);         /* keep the first reason */
        Hold_Motor(i);
        return;
    }
    if (state != CS_MOVING || m->arrived) return;

    int32_t speed = m->dir * esc[i].erpm;
    int     check = (now - move_start > STARTUP_MS);

    if (m->dir * (Position(i) - m->target) >= 0) {
        Hold_Motor(i);
    } else if (m->dir * (Position(i) - m->from) < -BACKWARDS_TICKS) {
        Stop_Fault(CF_BACKWARDS);
    } else if (check && speed > CLIMB_ERPM + SPEED_MARGIN_ERPM) {
        Stop_Fault(CF_FAST);
    } else if (check && speed < CLIMB_ERPM - SPEED_MARGIN_ERPM) {
        if (!m->slow_since) m->slow_since = now;
        if (now - m->slow_since >= SLOW_MS) Stop_Fault(CF_SLOW);
    } else {
        m->slow_since = 0;
    }
}

static void Check_Move(uint32_t now)
{
    if (state == CS_MOVING) {
        if (motor[0].arrived && motor[1].arrived) {
            if (done + 1 < CLIMB_STEPS) {
                done++;
                finished = 1;
                state    = CS_HOLDING;
            } else {
                state      = CS_BRAKING;                /* last move: brake, then let go */
                move_start = now;
            }
        } else if (now - move_start > move_limit) {
            Stop_Fault(CF_TIMEOUT);
        }
    } else if (state == CS_BRAKING) {
        int still = abs32(esc[0].erpm) <= STILL_ERPM && abs32(esc[1].erpm) <= STILL_ERPM;
        if (!still)            still_since = 0;
        else if (!still_since) still_since = now;

        if (still && now - still_since >= SETTLE_MS) {
            done = CLIMB_STEPS;
            Let_Go();
        } else if (now - move_start > SETTLE_MAX_MS) {
            Stop_Fault(CF_TIMEOUT);
        }
    }
}

static void Send_Command(uint32_t now)
{
    if ((int32_t)(now - next_send) < 0) return;

    int i = next_esc;
    uint32_t msg;
    int32_t  value;

    if (state == CS_OFF) {
        if (!zero_rounds) return;
        msg   = MSG_CURRENT;
        value = 0;
    } else if (state == CS_BRAKING) {
        msg   = MSG_BRAKE;
        value = CLIMB_BRAKE_MA;
    } else if (state == CS_MOVING && !motor[i].arrived) {
        msg   = MSG_RPM;
        value = motor[i].dir * CLIMB_ERPM;
    } else {
        msg   = MSG_POSITION;
        value = motor[i].hold_mdeg * 1000;
    }

    if (!Esc_Send(i, msg, value)) return;
    if (state == CS_OFF) zero_rounds--;
    next_esc  = (uint8_t)!i;
    next_send = now + SEND_MS;
}

/* ---------- blue button, test only ---------- */
#if CLIMB_BLUE_BUTTON
static void Button_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin  = GPIO_PIN_13;                               /* pressed = high */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &g);
}

/* 1 once per press. A button held at power-on doesn't count. */
static int Button_Pressed(uint32_t now)
{
    static uint8_t  raw = 1, stable = 1;
    static uint32_t since;
    uint8_t r = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET);

    if (r != raw) {
        raw   = r;
        since = now;
    } else if (r != stable && now - since >= 30) {
        stable = r;
        return r;
    }
    return 0;
}
#endif

/* ---------- public ---------- */
HAL_StatusTypeDef Climb_Init(FDCAN_HandleTypeDef *hfdcan)
{
#if CLIMB_BLUE_BUTTON
    Button_Init();
#endif
    return Esc_Init(hfdcan);
}

void Climb_Apply(const Cmd_t *c)
{
#if CLIMB_BLUE_BUTTON
    (void)c;
#else
    uint8_t step = (uint8_t)((c->flags & MASK_CLIMB_STEP) >> CLIMB_STEP_SHIFT);

    armed = (c->flags & FLAG_ARMED) ? 1 : 0;
    if (!armed) return;                                 /* Climb_Update() handles the disarm */

    if (!(c->flags & FLAG_CLIMB_GO)) {
        go_ready = 1;
        Pause();
    } else if (go_ready && step == done + 1) {
        go_ready = 0;
        Esc_Copy();
        Start_Move(HAL_GetTick());
    }
#endif
}

void Climb_Update(uint32_t last_cmd_tick)
{
    uint32_t now = HAL_GetTick();
    Esc_Copy();

#if CLIMB_BLUE_BUTTON
    (void)last_cmd_tick;
    if (Button_Pressed(now)) {
        if (state == CS_MOVING || state == CS_BRAKING) {
            Pause();
        } else {
            if (done == CLIMB_STEPS) done = 0;
            Start_Move(now);
        }
    }
#else
    uint8_t live = armed && (int32_t)(now - last_cmd_tick) < CLIMB_LINK_TIMEOUT_MS;
    if (!live) {
        go_ready = 0;                                   /* GO = 0 is needed again after this */
        if (state == CS_OFF && !locked) {
            fault = CF_NONE;
            if (!armed && done == CLIMB_STEPS) done = 0;    /* finished and disarmed: ready for a new climb */
        }
#if CLIMB_HOLD_ON_DISARM
        Pause();
#else
        if (state != CS_OFF) {
            locked = 1;
            fault  = CF_RELEASED;
            Let_Go();
        }
#endif
    }
#endif

    for (int i = 0; i < 2 && state != CS_OFF; i++) Check_Motor(i, now);
    Check_Move(now);
    Send_Command(now);
}

ClimbState_t Climb_GetState(void) { return state; }
ClimbFault_t Climb_GetFault(void) { return fault; }
uint16_t     Climb_GetStep(void)  { return done; }

uint8_t Climb_IsRaised(void)
{
    if (state == CS_OFF)    return locked;              /* locked: position unknown, so assume raised */
    if (state != CS_HOLDING) return 1;
    return Position(0) > CLIMB_RAISED_TICKS || Position(1) > CLIMB_RAISED_TICKS;
}

uint16_t Climb_GetMechState(void)
{
    if (fault) return MECH_STATE_FAULT;
    switch (state) {
    case CS_MOVING:
    case CS_BRAKING: return MECH_STATE_MOVING;
    case CS_HOLDING: return MECH_STATE_ON;
    default:         return MECH_STATE_OFF;
    }
}
