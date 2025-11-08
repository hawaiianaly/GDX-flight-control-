#ifndef __MS5611_H
#define __MS5611_H

#include "stm32f4xx_hal.h"

#define ms5611_slave_addr      0x77
#define ms5611_reset_reg       0x1E
#define ms5611_prom_1          0xA2
#define ms5611_prom_2          0xA4
#define ms5611_prom_3          0xA6
#define ms5611_prom_4          0xA8
#define ms5611_prom_5          0xAA
#define ms5611_prom_6          0xAC
#define ms5611_d1_osr4096      0X48
#define ms5611_d2_osr4096      0x58
#define ms5611_adc             0x00

typedef struct {
	uint16_t C[6];
	uint32_t D[2];
	int64_t dT;
	int32_t temp;
	int64_t off;
	int64_t sens;
	int32_t p;
}ms5611_data;

extern ms5611_data *data;

void ms5611_init(void);
void ms5611_get_temp(void);
void ms5611_get_press(void);
float ms5611_calculate(void);


#endif
