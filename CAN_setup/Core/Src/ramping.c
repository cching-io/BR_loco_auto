/*
 * ramping.c
 *
 *  Created on: Dec 3, 2026
 *      Author: User
 */
#include "ramping.h"


float Ramp_Calc(float target , float ramped){
	if(target - ramped < 0){
		float diff = RAMP_STEP;
	}
	if(target - ramped >= 0){
		float diff = -RAMP_STEP;
	}
	return ramped + diff;
}

