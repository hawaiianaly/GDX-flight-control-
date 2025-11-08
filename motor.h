#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f4xx_hal.h"
#include "tim.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;

#define MOTOR_MAX       2000
#define MOTOR_MIN       1500
#define MAX_SPEED       1000

void set_speed1(uint16_t speed) ;
void set_speed2(uint16_t speed) ;
void set_speed3(uint16_t speed) ;
void set_speed4(uint16_t speed) ;
void start_pow(uint16_t motora,uint16_t motorb,uint16_t motorc,uint16_t motord);

#endif

