/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"
#include "stdio.h"
#include "hmc5883l.h "
#include <math.h>
#include "ms5611.h"
#include "motor.h"
#include "sbus.h"
#include "pid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
float pitch,roll,yaw;
float height;
uint32_t res_last=0.0f;
char buf[20];
typedef struct {
	uint16_t x_min;
	uint16_t x_max;
	uint16_t y_min;
	uint16_t y_max;
	uint16_t z_min;
	uint16_t z_max;
}hmcdata;
#define   _PI  3.141592653589793f
#define   _f    0.3f
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
extern I2C_HandleTypeDef hi2c2;
extern I2C_HandleTypeDef hi2c1;
extern DMA_HandleTypeDef hdma_usart1_rx;
uint8_t rx_sbuf[2][SBUS_FRAME_LEN];
extern uint8_t is_ready;
extern uint8_t idx;
extern HMC5883L_T g_tMag;
uint16_t middle_value=560;
short gx;
short gy;
short gz;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

	
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C2_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_4);
  hmc5883l_Init();
  	OLED_Init();
	mpu_init();
	mpu_dmp_init();
  HAL_Delay(10);
  ms5611_init();
  hmcdata hmcdata_c;
  hmcdata_c.x_min=1e4;
  hmcdata_c.x_max=0;
  hmcdata_c.y_min=1e4;
  hmcdata_c.y_max=0;
  hmcdata_c.z_min=1e4;
  hmcdata_c.z_max=0;
  uint8_t count=0;
  float r_time=15.0f;
  float abs_h;
  int counts=100;
  while(count<15){     	  //calibration the error of hmc5883l
	  OLED_ShowString(0,16,"CW360 in 15 sces",OLED_8X16);	  
	  hmc5883l_ReadData();
	  if(hmcdata_c.x_min>g_tMag.X) hmcdata_c.x_min=g_tMag.X;
	  if(hmcdata_c.x_max<g_tMag.X) hmcdata_c.x_max=g_tMag.X;
	  if(hmcdata_c.y_min>g_tMag.Y) hmcdata_c.y_min=g_tMag.Y;
	  if(hmcdata_c.y_max<g_tMag.Y) hmcdata_c.y_max=g_tMag.Y;
	  if(hmcdata_c.z_min>g_tMag.Z) hmcdata_c.z_min=g_tMag.Z;
	  if(hmcdata_c.z_max<g_tMag.Z) hmcdata_c.z_max=g_tMag.Z;
	  count++;
	  OLED_ShowFloatNum(0,32,r_time,2,1,OLED_8X16);
	  r_time-=0.1f;
	  OLED_Update();
	HAL_Delay(100);
  }
  while(counts--) {
	  ms5611_get_press();
	  ms5611_get_temp();
	  ms5611_calculate();
  }
  	  ms5611_get_press();
	  ms5611_get_temp();
  abs_h=ms5611_calculate();
  OLED_Clear();
  OLED_Update();
  float offset_x;
  float offset_y;
  float offset_z;
  offset_x=(hmcdata_c.x_min+hmcdata_c.x_max)/2;
  offset_y=(hmcdata_c.y_min+hmcdata_c.y_max)/2;
  offset_z=(hmcdata_c.z_min+hmcdata_c.z_max)/2; 
  float Gasx;
  float Gasy;
  float Gasz;
  float yaw_c;
 HAL_UARTEx_ReceiveToIdle_DMA(&huart1,rx_sbuf[idx],SBUS_FRAME_LEN);
  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
  uint8_t *frame=NULL;
  int16_t target_pitch;
  int16_t target_roll;
  int16_t target_yaw;
//    uint8_t device_found = 0;
//for(uint8_t i = 0; i < 128; i++)
//{
//  if(HAL_I2C_IsDeviceReady(&hi2c1, i<<1, 1, 100) == HAL_OK)
//  {
//    device_found = 1;
//  	  sprintf((char*)buf,"ID:0x%02X",i);
//	  OLED_ShowString(0,48,buf,OLED_8X16);
//	  
//    break; // stop scan if find device
//  }
//}
//if(!device_found)
//{
//  OLED_ShowString(0, 48, "I2C No Device!", OLED_8X16);
//}
//OLED_Update();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  ms5611_get_press();
	  ms5611_get_temp();
	  height=ms5611_calculate();
	  MPU_Get_Gyroscope(&gx,&gy,&gz);
		mpu_dmp_get_data(&pitch,&roll,&yaw);
	  hmc5883l_ReadData();
	  if(is_ready==1) {
		 frame=rx_sbuf[idx^1];
		  if(is_correct(frame)) {
			  decode(frame);
			  is_ready=0;
		  }
	  }
	  pid_init();
	sprintf((char *)buf,"pitch=%.2f  ",pitch);
	OLED_ShowString(0,0,buf,OLED_8X16);
	sprintf((char *)buf,"roll=%.2f  ",roll);
	 OLED_ShowString(0,16,buf,OLED_8X16);
	  float corr_x=-g_tMag.Y;
	  float corr_y=g_tMag.X;
	  float corr_z=g_tMag.Z;
//    float Xcal = corr_x - offset_x;
//    float Ycal = corr_y - offset_y;
//    float Zcal = corr_z - offset_z;
	float Xcal = corr_x - 0;
    float Ycal = corr_y - 0;
    float Zcal = corr_z - 0;
	  Gasx=Xcal/1090;
	  Gasy=Ycal/1090;
	  Gasz=Zcal/1090;
	  float xcomp=Gasx*cos(pitch)+Gasy*sin(roll)*sin(pitch)-Gasz*cos(roll)*sin(pitch);
	  float ycomp=Gasy*cos(roll)+Gasz*sin(roll);	
	  yaw_c=atan2(Gasy,Gasx);
	  yaw_c=yaw_c*180/_PI;
	  if(yaw_c<0) yaw_c+=360;
	yaw_c=(_f*yaw_c+(1-_f)*res_last);
	res_last=yaw_c;	
	
	target_pitch=((values[1]-middle_value)*30/400);
	target_roll=((values[0]-middle_value)*30/400);
	target_yaw=((values[1]-middle_value)*50/400);
	pid_power(yaw_c+target_yaw,target_pitch,target_roll,pitch,roll,yaw_c,gx,gy,gz);
		
	  sprintf((char*)buf,"yaw:%.2f",yaw_c);
	  OLED_ShowString(0,32,buf,OLED_8X16);
	 OLED_ShowNum(0,48,values[1],5,OLED_8X16);
//	  sprintf((char*)buf,"height:%.2f",height-abs_h); 
		OLED_Update();
	   HAL_Delay(100);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
	
//}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
