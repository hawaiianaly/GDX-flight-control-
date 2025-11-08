#include "motor.h"

uint16_t ccr2speed(uint16_t speed)                //speed rang: 1~1000
{
	if(speed>=MAX_SPEED) speed=MAX_SPEED;
	else if(speed<=0) speed=0;
	uint16_t res=MOTOR_MIN+speed/2;
	return res;
}

void set_speed1(uint16_t speed) 
{
	ccr2speed(speed); 
    __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_1,speed);
}

void set_speed2(uint16_t speed)
{
	ccr2speed(speed); 
    __HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_2,speed);
}

void set_speed3(uint16_t speed) 
{
	ccr2speed(speed); 
    __HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_3,speed);
}

void set_speed4(uint16_t speed) 
{
	ccr2speed(speed); 
    __HAL_TIM_SetCompare(&htim8,TIM_CHANNEL_4,speed);
}

void start_pow(uint16_t motora,uint16_t motorb,uint16_t motorc,uint16_t motord)
{
	set_speed1(motora) ;
	set_speed2(motorb) ;
	set_speed3(motorc) ;
	set_speed4(motord) ;
}

