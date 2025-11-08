#include "PID.h"
#include "motor.h"
#include "sbus.h"

PID_data pitch_angle_rate;
PID_data roll_angle_rate;
PID_data yaw_angle_rate;
PID_data pitch_angle;
PID_data roll_angle;
PID_data yaw_angle;

uint16_t pwm_a;
uint16_t pwm_b;
uint16_t pwm_c;
uint16_t pwm_d;

uint16_t base_speed=1100;

float last_error=0;

void pid_init(void)
{
	pitch_angle_rate.kp= 0;
	pitch_angle_rate.ki= 0;
	pitch_angle_rate.kd= 0;
	pitch_angle_rate.output_max=150;
	pitch_angle_rate.output_min=-150;
	
	roll_angle_rate.kp= 0;
	roll_angle_rate.ki= 0;
	roll_angle_rate.kd= 0;
	roll_angle_rate.output_max=150;
	roll_angle_rate.output_min=-150;
	
    yaw_angle_rate.kp= 0;
	yaw_angle_rate.ki= 0;
	yaw_angle_rate.kd= 0;
	yaw_angle_rate.output_max=200;
	yaw_angle_rate.output_min=-200;
	
	pitch_angle.kp=0 ;
	pitch_angle.ki= 0;
	pitch_angle.kd= 0;
	pitch_angle.output_max=30;
	pitch_angle.output_min=-30;
	
	roll_angle.kp= 0;
	roll_angle.ki=0 ;
	roll_angle.kd= 0;
	roll_angle.output_max=30;
	roll_angle.output_min=-30;
	
	yaw_angle.kp= 0;
	yaw_angle.ki=0 ;
	yaw_angle.kd= 0;
	yaw_angle.output_max=50;
	yaw_angle.output_min=-50;
}

float pid_caculate(PID_data *pid,int target,int feedback)
{
	float error;
	float i_max;
	float i_min;
	float p_out;
	float i_out;
	float d_out;
	float res;
	error=target-feedback;
	p_out=pid->kp*error;
	i_out=(i_out+error);
	i_max=(pid->output_max-p_out)/pid->ki;
	i_min=(pid->output_min-p_out)/pid->ki;
	i_out=(i_out>i_max ? i_max :(i_out<i_min ? i_min : i_out));
	i_out*=pid->ki;
	d_out=(error-last_error)*pid->kd;
	pid->output=(p_out+i_out+d_out);
	pid->output=(pid->output>pid->output_max ? pid->output_max :(pid->output<pid->output_min ? pid->output_min : pid->output));
	last_error=error;
	return res;
}

void pid_power(int target_yaw,int target_pitch,int target_roll,int feedback_pitch,int feedback_roll,int feedback_yaw,uint16_t pitch_rate,uint16_t roll_rate,uint16_t yaw_rate)
{
	int target_x;
	int target_y;
	int target_z;
	int pow_x;
	int pow_y;
	int pow_z;
	target_x=(int)pid_caculate(&pitch_angle,target_pitch,feedback_pitch);
	target_y=(int)pid_caculate(&roll_angle,target_roll,feedback_roll);
	target_z=(int)pid_caculate(&yaw_angle,target_yaw,feedback_yaw);
	pow_x=(int)pid_caculate(&pitch_angle_rate,target_x,pitch_rate);
	pow_y=(int)pid_caculate(&roll_angle_rate,target_y,roll_rate);
	pow_z=(int)pid_caculate(&yaw_angle_rate,target_z,yaw_rate);
	
	pwm_a=base_speed-pow_x+pow_y-pow_z;
	pwm_b=base_speed-pow_x-pow_y+pow_z;
	pwm_c=base_speed+pow_x+pow_y+pow_z;
	pwm_d=base_speed+pow_x-pow_y-pow_z;
    pwm_a=(pwm_a>2000 ? 2000 :(pwm_a<1000 ? 1000 : pwm_a));
    pwm_b=(pwm_b>2000 ? 2000 :(pwm_b<1000 ? 1000 : pwm_b));
    pwm_c=(pwm_c>2000 ? 2000 :(pwm_c<1000 ? 1000 : pwm_c));
    pwm_d=(pwm_d>2000 ? 2000 :(pwm_d<1000 ? 1000 : pwm_d));	
	
	start_pow(pwm_a,pwm_b,pwm_c,pwm_d);
}


