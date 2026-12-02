/*
 * pid.h
 *
 *  Created on: Dec 2, 2026
 *      Author: User
 */

/*
 * pid.h - Simple PID controller (one instance per motor)
 *
 * Used here as a speed loop:  target rpm -> PID -> current command
 */
#ifndef PID_H
#define PID_H

typedef struct {
    float kp;          /* proportional gain */
    float ki;          /* integral gain */
    float kd;          /* derivative gain */

    float iout;        /* accumulated I term (already multiplied by ki) */
    float prev_error;  /* error from last call, for D term */

    float i_max;       /* limit for I term, in output units (anti-windup) */
    float out_max;     /* limit for total output (e.g. C620_CURRENT_MAX) */
} PID_t;

void  PID_Init(PID_t *pid, float kp, float ki, float kd, float i_max, float out_max);
void  PID_Reset(PID_t *pid);
float PID_Calc(PID_t *pid, float target, float measured);

#endif /* PID_H */
