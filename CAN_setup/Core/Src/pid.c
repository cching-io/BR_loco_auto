/*
 * pid.c
 *
 *  Created on: Dec 2, 2026
 *      Author: User
 */
/*
 * pid.c - Simple PID controller
 */
#include "pid.h"

/* Limit v to the range -lim .. +lim */
static float clampf(float v, float lim)
{
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd, float i_max, float out_max)
{
    pid->kp      = kp;
    pid->ki      = ki;
    pid->kd      = kd;
    pid->i_max   = i_max;
    pid->out_max = out_max;
    PID_Reset(pid);
}

/* Clear the memory of the controller (call when stopping / re-enabling) */
void PID_Reset(PID_t *pid)
{
    pid->iout       = 0.0f;
    pid->prev_error = 0.0f;
}

/* Call at a fixed rate (here 1 kHz). Returns the output (current command). */
float PID_Calc(PID_t *pid, float target, float measured)
{
    /* 1. How far are we from the target? */
    float error = target - measured;

    /* 2. P: push proportional to the error */
    float pout = pid->kp * error;

    /* 3. I: keep adding a little every cycle while error remains,
     *       so the output keeps growing until the speed matches.
     *       Multiplying by ki here (not later) means changing ki
     *       while running won't cause a sudden jump.               */
    pid->iout += pid->ki * error;
    pid->iout  = clampf(pid->iout, pid->i_max);   /* anti-windup */

    /* 4. D: react to how fast the error is changing */
    float dout = pid->kd * (error - pid->prev_error);
    pid->prev_error = error;

    /* 5. Sum and limit to what the ESC accepts */
    float out = pout + pid->iout + dout;
    return clampf(out, pid->out_max);
}

