/*
 * ramping.c
 *
 *  Created on: Dec 3, 2026
 *      Author: User
 */
#include "ramping.h"


float Ramp_Calc(float target , float ramped){
	float diff = target - ramped;

	if (diff > RAMP_STEP){
		diff =  RAMP_STEP;
	}
	else if (diff < -RAMP_STEP){
		diff = -RAMP_STEP;
	}

	return ramped + diff;
}

