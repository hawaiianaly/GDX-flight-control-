#include "ms5611.h"
#include "string.h"
#include "stdlib.h"
#include "oled.h"
#include "math.h"

#define      _F     0.8f

extern I2C_HandleTypeDef hi2c1;

static ms5611_data data_inst;
float alt_pre=0.0f;
ms5611_data *data = &data_inst;
uint64_t t2=0;
uint64_t sens2=0;
uint64_t off2;
uint8_t buf_m[3];

static uint8_t ms5611_writereg(uint16_t regadd,uint8_t *data,uint8_t size)
{
	HAL_StatusTypeDef statue;
	statue=HAL_I2C_Mem_Write(&hi2c1,ms5611_slave_addr<<1,regadd,I2C_MEMADD_SIZE_8BIT,data,size,500);
	HAL_Delay(5);
	if(statue==HAL_OK) return 1;
	else return 0;
}

static uint8_t ms5611_readreg(uint16_t regadd,uint8_t *data,uint8_t size)
{
	HAL_StatusTypeDef statue;
	statue=HAL_I2C_Mem_Read(&hi2c1,ms5611_slave_addr<<1,regadd,I2C_MEMADD_SIZE_8BIT,data,size,500);
	HAL_Delay(5);
	if(statue==HAL_OK) return 1;
	else return 0;
}

void ms5611_write(uint16_t regadd,uint8_t data)
{
	ms5611_writereg(regadd,&data,1);
}

void ms5611_read(uint16_t regadd,uint8_t *data) 
{
	ms5611_readreg(regadd,data,1);
}

void ms5611_reset(void)
{
	uint8_t cmd=0x1E;
	HAL_I2C_Master_Transmit(&hi2c1,ms5611_slave_addr<<1,&cmd,1,1000);
	HAL_Delay(10);
}

void ms5611_init(void)
{
	
	memset(data,0,sizeof(ms5611_data));
	ms5611_reset();
	uint8_t prom_buf[2];
	ms5611_readreg(ms5611_prom_1, prom_buf, 2);
	data->C[0]=(prom_buf[0]<<8)|prom_buf[1];
	ms5611_readreg(ms5611_prom_2, prom_buf, 2);
	data->C[1]=(prom_buf[0]<<8)|prom_buf[1];	
	ms5611_readreg(ms5611_prom_3, prom_buf, 2);
	data->C[2]=(prom_buf[0]<<8)|prom_buf[1];	
	ms5611_readreg(ms5611_prom_4, prom_buf, 2);
	data->C[3]=(prom_buf[0]<<8)|prom_buf[1];	
	ms5611_readreg(ms5611_prom_5, prom_buf, 2);
	data->C[4]=(prom_buf[0]<<8)|prom_buf[1];	
	ms5611_readreg(ms5611_prom_6, prom_buf, 2);
	data->C[5]=(prom_buf[0]<<8)|prom_buf[1];	
}

void ms5611_get_temp(void)
{
//	HAL_I2C_Master_Transmit(&hi2c1,ms5611_slave_addr<<1,(uint8_t*)ms5611_d2_osr4096,1,1000);
	uint8_t cmd = 0x58;
	if (HAL_I2C_Master_Transmit(&hi2c1, ms5611_slave_addr<<1, &cmd, 1, 100) != HAL_OK)
		OLED_ShowString(0,48,"error",OLED_8X16);
	OLED_Update();
	HAL_Delay(10);
	ms5611_readreg(ms5611_adc, buf_m, 3);
//	if (!ms5611_readreg(ms5611_adc, buf_m, 3)) 
//    OLED_ShowString(0,48,"error",OLED_8X16);
//	else OLED_ShowString(0,48,"suc",OLED_8X16);
//	OLED_Update();
	data->D[1]=((uint32_t)buf_m[0]<<16)|((uint32_t)buf_m[1]<<8)|(uint32_t)buf_m[2];
//	memset(buf_m,0,sizeof(buf_m));
}

void ms5611_get_press(void)
{
//	HAL_I2C_Master_Transmit(&hi2c1,ms5611_slave_addr<<1,(uint8_t*)ms5611_d1_osr4096,1,1000);
	uint8_t cmd = 0x48;
	if (HAL_I2C_Master_Transmit(&hi2c1, ms5611_slave_addr<<1, &cmd, 1, 100) != HAL_OK)
		OLED_ShowString(0,48,"error",OLED_8X16);
	OLED_Update();
	HAL_Delay(10);
	ms5611_readreg(ms5611_adc,buf_m,3);
	data->D[0]=((uint32_t)buf_m[0]<<16)|((uint32_t)buf_m[1]<<8)|(uint32_t)buf_m[2];
//	memset(buf_m,0,sizeof(buf_m));
}

float ms5611_calculate(void)
{
    int64_t dT = data->D[1] - ((int64_t)data->C[4] << 8);  
    int32_t temp = 2000 + (dT * (int64_t)data->C[5]) / (1LL << 23);  
    int64_t off = ((int64_t)data->C[1] << 17) + (dT * data->C[3]) / (1LL << 6);
    int64_t sens = ((int64_t)data->C[0] << 16) + (dT * data->C[2]) / (1LL << 7);
    if (temp < 2000) {
        int32_t t2 = (dT * dT) / (1LL << 31);
        int64_t off2 = 5 * ((temp - 2000) * (temp - 2000)) / 2;
        int64_t sens2 = 5 * ((temp - 2000) * (temp - 2000)) / 4;
        if (temp < -1500) {
            int32_t t3 = ((temp + 1500) * (temp + 1500)) * 16;
            off2 += 7 * t3;
            sens2 += 11 * t3 / 2;
        }
        temp -= t2;
        off -= off2;
        sens -= sens2;
    }
    int32_t p = (data->D[0] * sens / (1LL << 21) - off) / (1LL << 15);
    data->dT = dT;
    data->temp = temp;
    data->off = off;
    data->sens = sens;
    data->p = p;
	float p_hpa=data->p*0.01f/2;
	float p0=1013.25f;
	float T=(data->temp*0.01f)+273.15f;
	const float L  = 0.0065f;
    const float g  = 9.80665f;
    const float R  = 287.05f;
    float altitude = (T / L) * (1.0f - powf(p_hpa / p0, (R * L) / g));
//	altitude=_F*alt_pre+(1-_F)*altitude;
//	alt_pre=altitude;
	return altitude;
}
