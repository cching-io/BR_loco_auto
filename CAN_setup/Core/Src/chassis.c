/*
 * chassis.c - 4-wheel chassis: command -> wheel speeds, braking, position hold
 */
#include "chassis.h"
#include "c620.h"
#include "pid.h"
#include "main.h"      // HAL_GetTick, __disable_irq / __enable_irq

/* +1 or -1 per wheel so that a positive speed rolls the robot FORWARD.
 * TEST EACH WHEEL: send a small positive speed to one wheel and flip its
 * sign here if it rolls backwards. Order: FL, FR, RL, RR (wheel position). */
static const float wheel_dir[4] = { +1.0f, -1.0f, +1.0f, -1.0f };

/* Which C620 ESC ID drives each wheel, order FL, FR, RL, RR.
 * If an ESC is moved or replaced, change only this table.
 * Allowed IDs: 1..8, each used once. */
static const uint8_t wheel_esc[4] = { 2, 1, 3, 4 };
#define FB(i) c620_fb[wheel_esc[i] - 1]      /* feedback of wheel i */

/* ---------- shared between main loop and TIM6 interrupt ---------- */
static volatile uint8_t ch_armed   = 0;
static volatile uint8_t ch_link_ok = 0;
static volatile uint8_t ch_slow    = 0;
static volatile float   ch_cmd_rpm[4];          // rotor rpm, motor direction
static float            ch_max_cms = CHASSIS_MAX_CMS;   // main loop only: limit from a mechanism

/* ---------- used only inside the 1 kHz loop ---------- */
static PID_t   spd_pid[4];
static PID_t   pos_pid[4];
static float   ramped[4];                       // ramped speed target, rotor rpm
static int32_t hold_pos[4];                     // ticks latched when hold starts
static uint16_t still_ms = 0;
static uint16_t stop_ms  = 0;                   // time spent in CH_STOPPING
static uint8_t  stop_drop[4];                   // 1 = wheel went silent during this stop, not braked
static volatile ChassisState_t state = CH_KILLED;
static volatile uint8_t motor_fault = 0;        // a motor went offline while armed; cleared by disarming

static float absf(float x) { return (x < 0.0f) ? -x : x; }

/* Signed difference: the feedback may be newer than our reading of the clock */
static int Motor_Online(int i)
{
    return (int32_t)(HAL_GetTick() - FB(i).last_rx_tick) < MOTOR_ONLINE_MS;
}

/* Zero current on all wheels (they coast) and forget the PID history */
static void Release_Wheels(void)
{
    for (int i = 0; i < 4; i++) {
        PID_Reset(&spd_pid[i]);
        PID_Reset(&pos_pid[i]);
        C620_SetCurrent(wheel_esc[i], 0);
    }
    still_ms = 0;
    C620_SendCurrents();
}

static float Ramp_Step(float target, float cur);

/* One tick of braking to 0. A wheel that stops replying gets 0 current for the
 * rest of the stop (its speed is unknown); the others keep braking.
 * Returns 1 when the current should be cut: stopped, too long, or no motor left. */
static int Stop_Step(const float *meas)
{
    int stopped = 1, braking = 0;

    for (int i = 0; i < 4; i++) {
        if (!Motor_Online(i)) stop_drop[i] = 1;
        if (stop_drop[i]) {
            PID_Reset(&spd_pid[i]);
            C620_SetCurrent(wheel_esc[i], 0);
            continue;
        }
        braking   = 1;
        ramped[i] = Ramp_Step(0.0f, ramped[i]);
        C620_SetCurrent(wheel_esc[i], (int32_t)PID_Calc(&spd_pid[i], ramped[i], meas[i]));
        if (absf(meas[i]) > HOLD_SPEED_RPM || absf(ramped[i]) > HOLD_SPEED_RPM) stopped = 0;
    }
    still_ms = stopped ? (uint16_t)(still_ms + 1) : 0;
    stop_ms++;
    return !braking || still_ms >= HOLD_DELAY_MS || stop_ms >= STOP_TIMEOUT_MS;
}

/* Ramp with two rates: gentle when speeding up, stronger when slowing down */
static float Ramp_Step(float target, float cur)
{
    float diff = target - cur;
    int slowing = (cur > 0.0f && diff < 0.0f) || (cur < 0.0f && diff > 0.0f);
    float step = slowing ? DECEL_STEP_RPM : ACCEL_STEP_RPM;

    if (diff >  step) diff =  step;
    if (diff < -step) diff = -step;
    return cur + diff;
}

void Chassis_Init(void)
{
    for (int i = 0; i < 4; i++) {
        PID_Init(&spd_pid[i], SPEED_KP, SPEED_KI, 0.0f, SPEED_IMAX, CHASSIS_CURRENT_MAX);
        PID_Init(&pos_pid[i], POS_KP, 0.0f, 0.0f, 0.0f, POS_OUT_MAX);
        ramped[i]     = 0.0f;
        ch_cmd_rpm[i] = 0.0f;
    }
    state = CH_KILLED;
}

/* ---------- main loop ---------- */
void Chassis_Apply(const Cmd_t *c)
{
    /* 1. limit in cm/s: if any wheel is too fast, scale ALL wheels by the
     *    same factor so the robot keeps its direction (clipping one wheel
     *    would make it curve) */
    float cms[4];
    float limit   = (c->flags & FLAG_SLOW) ? CHASSIS_SLOW_CMS : CHASSIS_MAX_CMS;
    float biggest = 0.0f;
    if (limit > ch_max_cms) limit = ch_max_cms;

    for (int i = 0; i < 4; i++) {
        cms[i] = (float)c->wheel_cms[i];
        if (absf(cms[i]) > biggest) biggest = absf(cms[i]);
    }
    if (biggest > limit) {
        float scale = limit / biggest;
        for (int i = 0; i < 4; i++) cms[i] *= scale;
    }

    /* 2. the one conversion: cm/s -> rotor rpm, in motor direction */
    float rpm[4];
    for (int i = 0; i < 4; i++)
        rpm[i] = cms[i] * CMS_TO_ROTOR_RPM * wheel_dir[i];

    /* write all 4 at once so the 1 kHz loop never sees a half-new set */
    __disable_irq();
    for (int i = 0; i < 4; i++) ch_cmd_rpm[i] = rpm[i];
    ch_armed = (c->flags & FLAG_ARMED) ? 1 : 0;
    ch_slow  = (c->flags & FLAG_SLOW)  ? 1 : 0;
    __enable_irq();
}

/* Used from the next command on, so within 20 ms */
void Chassis_SetMaxCms(float cms)
{
    ch_max_cms = cms;
}

void Chassis_Task(uint32_t last_cmd_tick)
{
    ch_link_ok = (HAL_GetTick() - last_cmd_tick) < LINK_TIMEOUT_MS;
}

/* ---------- TIM6, every 1 ms ---------- */
void Chassis_Update1kHz(void)
{
    float meas[4];
    for (int i = 0; i < 4; i++) meas[i] = (float)FB(i).speed_rpm;

    /* A motor that stops replying while armed is a fault. It stays set until
     * disarmed, so the robot can't start moving again by itself. */
    if (!ch_armed) {
        motor_fault = 0;
    } else {
        for (int i = 0; i < 4; i++)
            if (!Motor_Online(i)) motor_fault = 1;
    }

    /* Disarmed or fault: brake first, then cut the current */
    if (!ch_armed || motor_fault) {
        int cut = (state == CH_KILLED || state == CH_FAULT);     // already off: stay off

        if (!cut) {
            if (state != CH_STOPPING) {                          // start braking from the real speed
                for (int i = 0; i < 4; i++) {
                    ramped[i]    = meas[i];
                    stop_drop[i] = 0;
                }
                still_ms = 0;
                stop_ms  = 0;
                state    = CH_STOPPING;
            }
            cut = Stop_Step(meas);
        }
        if (cut) {
            state = ch_armed ? CH_FAULT : CH_KILLED;
            Release_Wheels();                                    // 0 current, sends the frame
        } else {
            C620_SendCurrents();
        }
        return;
    }

    /* just armed (or armed again while stopping): ramp from the real speed (no jerk) */
    if (state == CH_KILLED || state == CH_STOPPING) {
        for (int i = 0; i < 4; i++) ramped[i] = meas[i];
        still_ms = 0;
        state    = CH_BRAKING;
    }

    /* targets: 0 when the link is lost */
    float tgt[4];
    int any_cmd = 0;
    for (int i = 0; i < 4; i++) {
        tgt[i] = ch_link_ok ? ch_cmd_rpm[i] : 0.0f;
        if (tgt[i] != 0.0f) any_cmd = 1;
    }

    /* state changes */
    if (any_cmd) {
        if (state == CH_HOLDING) {                       // leave hold smoothly
            for (int i = 0; i < 4; i++) {
                PID_Reset(&pos_pid[i]);
                ramped[i] = meas[i];
            }
        }
        state    = CH_DRIVING;
        still_ms = 0;
    } else {
        if (state == CH_DRIVING) state = CH_BRAKING;

        if (state == CH_BRAKING) {
            int stopped = 1;
            for (int i = 0; i < 4; i++)
                if (absf(meas[i]) > HOLD_SPEED_RPM || absf(ramped[i]) > HOLD_SPEED_RPM)
                    stopped = 0;

            still_ms = stopped ? (uint16_t)(still_ms + 1) : 0;

            if (still_ms >= HOLD_DELAY_MS) {             // start holding here
                for (int i = 0; i < 4; i++) {
                    hold_pos[i] = FB(i).total_ticks;
                    PID_Reset(&pos_pid[i]);
                    ramped[i] = 0.0f;
                }
                state = CH_HOLDING;
            }
        }
    }

    /* per wheel: speed target -> speed PID -> current */
    for (int i = 0; i < 4; i++) {
        float spd_target;

        if (state == CH_HOLDING) {
            int32_t err = hold_pos[i] - FB(i).total_ticks;
            if (err > -HOLD_DEADBAND_TICKS && err < HOLD_DEADBAND_TICKS) {
                spd_target = 0.0f;                       // close enough: just resist
                PID_Reset(&pos_pid[i]);
            } else {
                spd_target = PID_Calc(&pos_pid[i], (float)err, 0.0f);
            }
        } else {
            ramped[i]  = Ramp_Step(tgt[i], ramped[i]);
            spd_target = ramped[i];
        }

        float out = PID_Calc(&spd_pid[i], spd_target, meas[i]);
        C620_SetCurrent(wheel_esc[i], (int32_t)out);
    }
    C620_SendCurrents();
}

/* ---------- telemetry getters (main loop) ---------- */
int16_t Chassis_GetWheelCms(int i)
{
    float cms = (float)FB(i).speed_rpm * wheel_dir[i] * ROTOR_RPM_TO_CMS;
    return (int16_t)(cms + (cms >= 0.0f ? 0.5f : -0.5f));   // round
}

int32_t Chassis_GetWheelPosMm(int i)
{
    float mm = (float)FB(i).total_ticks * wheel_dir[i] * MM_PER_TICK;
    return (int32_t)mm;
}

uint16_t Chassis_GetStatus(void)
{
    uint16_t s = 0;

    if (ch_armed)    s |= STATUS_ARMED;
    if (!ch_link_ok) s |= STATUS_CMD_TIMEOUT;
    if (ch_slow)     s |= STATUS_SLOW_MODE;
    if (motor_fault) s |= STATUS_FAULT;
    for (int i = 0; i < 4; i++)
        if (Motor_Online(i))
            s |= (uint16_t)(STATUS_MOTOR1_OK << i);
    return s;
}

uint8_t Chassis_GetMaxTemp(void)
{
    uint8_t t = 0;
    for (int i = 0; i < 4; i++)
        if (FB(i).temp > t) t = FB(i).temp;
    return t;
}

ChassisState_t Chassis_GetState(void)
{
    return state;
}
