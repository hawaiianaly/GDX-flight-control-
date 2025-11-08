#ifndef __SBUS_H
#define __SBUS_H

#include "stm32f4xx_hal.h"

extern UART_HandleTypeDef huart1;

#define SBUS_FRAME_LEN              25
#define SBUS_FRAME_HEAD             0x0F
#define SBUS_CHANNEL_NUM            16
#define SBUS_OFFSET                 172
#define SBUS_FACTOR                 (1000.0f / (1811 - 172))

extern uint16_t values[SBUS_CHANNEL_NUM];

typedef struct{
	int8_t index;
	int8_t move_r;
	int8_t mask;
	int8_t move_l;
}pos;

extern const pos sbus_decoder[SBUS_CHANNEL_NUM][3] ;

uint8_t is_correct(uint8_t *data);
void decode(uint8_t *frame);

#endif
