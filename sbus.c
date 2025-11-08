#include "sbus.h"

extern uint8_t rx_sbuf[2][SBUS_FRAME_LEN];
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
uint16_t values[SBUS_CHANNEL_NUM];
uint8_t is_ready=0;
uint8_t idx=0;
uint8_t is_correct(uint8_t *data);
uint16_t pre_value=563;

const pos sbus_decoder[SBUS_CHANNEL_NUM][3] = {                                       
    {{0, 0, 0x7F, 0}, {1, 0, 0x0F, 7}, {0, 0, 0x00, 0}},  
    {{1, 4, 0x0F, 0}, {2, 0, 0x7F, 4}, {0, 0, 0x00, 0}}, 
    {{2, 7, 0x01, 0}, {3, 0, 0x7F, 1}, {4, 0, 0x07, 8}},
    {{4, 3, 0x1F, 0}, {5, 0, 0x3F, 5}, {0, 0, 0x00, 0}},  
    {{5, 6, 0x03, 0}, {6, 0, 0x7F, 2}, {7, 0, 0x03, 9}},
    {{7, 2, 0x3F, 0}, {8, 0, 0x1F, 6}, {0, 0, 0x00, 0}},  
    {{8, 5, 0x07, 0}, {9, 0, 0x7F, 3}, {10, 0, 0x01, 10}},
    {{10, 1, 0x7F, 0}, {11, 0, 0x0F, 7}, {0, 0, 0x00, 0}},  
    {{11, 4, 0x0F, 0}, {12, 0, 0x7F, 4}, {0, 0, 0x00, 0}},  
    {{12, 7, 0x01, 0}, {13, 0, 0x7F, 1}, {14, 0, 0x07, 8}},  
    {{14, 3, 0x1F, 0}, {15, 0, 0x3F, 5}, {0, 0, 0x00, 0}}, 
    {{15, 6, 0x03, 0}, {16, 0, 0x7F, 2}, {17, 0, 0x03, 9}}, 
    {{17, 2, 0x3F, 0}, {18, 0, 0x1F, 6}, {0, 0, 0x00, 0}},  
    {{18, 5, 0x07, 0}, {19, 0, 0x7F, 3}, {20, 0, 0x01, 10}},  
    {{20, 1, 0x7F, 0}, {21, 0, 0x0F, 7}, {0, 0, 0x00, 0}},  
    {{21, 4, 0x0F, 0}, {22, 0, 0x7F, 4}, {0, 0, 0x00, 0}},  
};

void decode(uint8_t *frame);

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t size)
{
	if(huart==&huart1 && size==SBUS_FRAME_LEN ) {
		
		is_ready=1;
		idx^=1;
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,rx_sbuf[idx],SBUS_FRAME_LEN);
		  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
	}
}

uint8_t is_correct(uint8_t *data)
{
	if(data[0]!= SBUS_FRAME_HEAD || (data[24]&0xF0)!=0) {                   //check head and tail     GDX
		return 0;
	}
	return 1;
}

/*
    values[0]       roll
	values[1]       pitch
	values[2]       up/down
	values[4]       yaw
*/
void decode(uint8_t *frame)                                          //use oled_shownum  range: 0-1000;
{
	const pos *data;
	uint16_t value;
	for(int i=0;i<SBUS_CHANNEL_NUM;i++) {
		value=0;
		for(int j=0;j<3;j++) {
			data=&sbus_decoder[i][j];
			if(data->mask!=0) {
				uint16_t tmp=frame[1+data->index];
				tmp>>=data->move_r;
				tmp&=data->mask;
				tmp<<=data->move_l;
				value|=tmp;			
			}			
		}
		value &= 0x07ff;
		if(value-pre_value>500) value=pre_value;
		values[i]=value;
	}
}

