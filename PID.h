#ifndef __PID_H
#define __PID_H

#include "stm32f4xx_hal.h"

typedef struct {
	float output;
	float output_min;
	float output_max;
	float kp;
	float ki;
	float kd;
}PID_data;

void pid_init(void);
float pid_caculate(PID_data *pid,int target,int feedback);
void pid_power(int target_yaw,int target_pitch,int target_roll,int feedback_pitch,int feedback_roll,int feedback_yaw,uint16_t pitch_rate,uint16_t roll_rate,uint16_t yaw_rate);

#endif

