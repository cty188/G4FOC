/* USER CODE BEGIN Header */
/**
  ***********************************************************************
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
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "FOCMotor.h"
#include "BLDCmotor.h"
#include "FlashStorage.h"
#include "BspDriver.h"
#include "MT6701.h"
#include "pid.h"
#include "Usercan.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define VOLT_SUPPLY 12 //ï¿½ï¿½ï¿½ï¿½Ä¸ï¿½ßµï¿½Ñ¹
#define MAX_VOLT 6.9f  //ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ñ¹(ï¿½ï¿½Ð§Öµ)ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½VOLT_SUPPLY/ï¿½ï¿½ï¿½ï¿½3; 4010ï¿½ï¿½ï¿?:6.9V, 2804ï¿½ï¿½ï¿?:4V

float angle=0.0f;

uint16_t adc1_rawlist[3] = {0};
float adc1_currentlist[3] = {0};
float current_alpha_beta[2] = {0};
float current_dq_temp[2] = {0};

// FOCµçÁ÷»·PID¿ØÖÆÆ÷
Pid_t iq_pid, id_pid;
float iq_target = 0.2f;    // IqÄ¿±êÖµ
float id_target = 0.0f;    // IdÄ¿±êÖµ£¨Í¨³£Îª0£©
float uq_output = 0.0f;    // UqÊä³ö
float ud_output = 0.0f;    // UdÊä³ö

// FOCËÙ¶È»·PID¿ØÖÆÆ÷
Pid_t speed_pid;
float speed_target = 0.0f; // ËÙ¶ÈÄ¿±êÖµ£¨rad/s£©
float speed_feedback = 0.0f; // ËÙ¶È·´À¡Öµ£¨rad/s£©
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern TIM_HandleTypeDef htim2; // TIM2ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿?
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void ADC_to_Current_Injected(float current[3]);                                           
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// ADC×¢ï¿½ï¿½×ªï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ð¶Ï»Øµï¿½ï¿½ï¿½ï¿½ï¿?
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc)
{
  if(hadc->Instance == ADC1)
  {
    // ADC×¢ÈëÍ¨µÀ×ª»»Íê³ÉÖÐ¶Ï
    // ¿ÉÔÚ´Ë´¦ÉèÖÃ±êÖ¾Î»£¬±íÊ¾ÒÑ²É¼¯µ½×îÐÂµÄ×¢ÈëÍ¨µÀÊý¾Ý£¬±ãÓÚÖ÷Ñ­»·»ò¿ØÖÆÁ÷³Ì¶ÁÈ¡
  }
}

uint16_t tick_cnt = 0;
float prev_angle = 0.0f;
float vel = 0.0f;
float delta = 0.0f;
void SysTick_UserExec(void)
{
  // Ã¿2ms×öÒ»´Î½Ç¶ÈÓë½ÇËÙ¶È¸üÐÂÓëÎ»ÖÃ·¢ËÍ£¨·ÖÆµµ½500Hz£©
  if ((HAL_GetTick() & 0x1) == 0)
  {
    delta = shaft_angle - prev_angle;
    if (delta > _PI) delta -= _2PI; else if (delta < -_PI) delta += _2PI;
    vel = delta / 0.002f; // rad/s
    prev_angle = shaft_angle;

    UserCAN_SendPosition(POS_TX_ID, shaft_angle,vel);
  }

  tick_cnt++;
  if(tick_cnt >= 500)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_14);
		//HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    tick_cnt = 0;
  }
}

// ï¿½ï¿½ADCÔ­Ê¼Öµ×ªï¿½ï¿½Îªï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ö?
// Ö±ï¿½Ó´ï¿½×¢ï¿½ï¿½Í¨ï¿½ï¿½ï¿½ï¿½È¡ADC×ªï¿½ï¿½ï¿½ï¿½ï¿?
// current: ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½(A)
void ADC_to_Current_Injected(float current[3])
{
    uint16_t adc_raw[3];
    
    // ï¿½ï¿½×¢ï¿½ï¿½Í¨ï¿½ï¿½ï¿½ï¿½È¡×ªï¿½ï¿½ï¿½ï¿½ï¿??
    adc_raw[2] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    adc_raw[0] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
    adc_raw[1] = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);
    
    for(int i = 0; i < 3; i++)
    {
        // 12Î»ADCï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½4095ï¿½ï¿½Ó¦3.3V
        float voltage = (float)adc_raw[i] * 3.3f / 4095.0f;
        
        // È¥ï¿½ï¿½1.65VÆ«ï¿½ï¿½
        voltage -= 1.65f;
        
        // ï¿½ï¿½ï¿½ï¿½50ï¿½ï¿½ï¿½Å´ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ãµï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ëµï¿½Ñ¹
        voltage /= 50.0f;
        
        // ï¿½ï¿½ï¿½ï¿½Å·Ä·ï¿½ï¿½ï¿½É¼ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½I = U / Rï¿½ï¿½R = 10mï¿½ï¿½ = 0.01ï¿½ï¿½
        current[i] = voltage / 0.01f;
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	MX_TIM1_Init();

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
  MX_FDCAN1_Init();
  MX_USART1_UART_Init();
  MX_SPI3_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_SET);
	
	
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	HAL_ADCEx_InjectedStart(&hadc1);
	
	SimpleFOC_Init(); //FOCï¿½ï¿½Ê¼ï¿½ï¿½
  Kalman_Init(&angleFilter, 0.0005f, 0.1f); //¿¨¶ûÂüÂË²¨Æ÷³õÊ¼»¯
	
	// ³õÊ¼»¯FOCµçÁ÷»·PID¿ØÖÆÆ÷
	FOC_Current_PID_Init(&iq_pid, &id_pid);
	
	// ³õÊ¼»¯FOCËÙ¶È»·PID¿ØÖÆÆ÷
	FOC_Speed_PID_Init(&speed_pid);
	
  // Æô¶¯TIM2¶¨Ê±ÖÐ¶Ï£¨ÈçÐèÒªÖÜÆÚÐÔ¿ØÖÆ¿ÉÈ¡Ïû×¢ÊÍ£©
  HAL_TIM_Base_Start_IT(&htim2);

  // ·¢ËÍÒ»´Î CAN ²âÊÔ×Ö·û´®
//  CAN_Test_Send();
  uint32_t lastTick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		

    // CAN¿´ÃÅ¹·£ºÈôÒÑÊ¹ÄÜÇÒ³¬¹ý500msÎ´ÊÕµ½±¾»úIDÖ¡£¬×Ô¶¯Ê§ÄÜ
    if (motor_enabled)
    {
      uint32_t now = HAL_GetTick();
      if (now - lastRecvTime > 500)
      {
        motor_enabled = 0; // ³¬Ê±Ê§ÄÜ
      }
    }
//    if (HAL_GetTick() - lastTick >= 1) {
//      lastTick = HAL_GetTick();
//      // ï¿½ï¿½ï¿½ï¿½ÏµÍ³ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿?0.5Hz ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ÅºÅ£ï¿½ï¿½ï¿½Öµ 2.5ï¿½ï¿½ï¿½ï¿½Î§ï¿½Ú£ï¿½[-10, 10]ï¿½ï¿½
//      float t_s = (float)HAL_GetTick() * 0.001f;          // ï¿½ï¿½Ç°Ê±ï¿½ä£¨ï¿½ë£©
//      const float freq_hz = 0.5f;                          // Æµï¿½ï¿½ 0.5Hzï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ 2sï¿½ï¿½
//      const float amp = 1.0f;                              // ï¿½ï¿½ï¿?2.5 Nï¿½ï¿½mï¿½ï¿½Ê¾ï¿½ï¿½ï¿½ï¿½
//      const float bias = 0.0f;                             // Ö±ï¿½ï¿½Æ«ï¿½ï¿½ 0
//      float torq_sin = bias + amp * sinf(2.0f * 3.1415926f * freq_hz * t_s);
			
//		}
		//angle = angleRead();
		//uart_printf(angle);
		//HAL_Delay(500);
		//		ADC_to_Current_Injected(adc1_currentlist);
		//		Clarke_Transf(adc1_currentlist,current_alpha_beta);
		//		Park_Transf(current_alpha_beta, electricalAngle(), current_dq_temp);
		//		uq_output = PID_Calc(&iq_pid, current_dq_temp[1], iq_target);  // Iq??PID????
		//		ud_output = PID_Calc(&id_pid, current_dq_temp[0], id_target);  // Id??PID????
		
		
    // µç»úÊ¹ÄÜ¿ØÖÆ£ºÊ§ÄÜÔò¹Ø±ÕÈýÏàÊä³ö£¬²»Ö´ÐÐFOCÑ­»·
    if (motor_enabled)
    {
      setTargetVotage(uq_output, ud_output);
      loopFOC();
      // µãÁÁ LED0 ±íÊ¾Ê¹ÄÜ×´Ì¬
      HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);
    }
    else
    {
			uq_output = 0;ud_output=0;
      setTargetVotage(0.0f, 0.0f);
      __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 0);
      __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, 0);
      __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, 0);
			shaft_angle = shaftAngle();// Öá½Ç¶È
      // Ï¨Ãð LED0 ±íÊ¾Ê§ÄÜ×´Ì¬
      HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
    }
		// uart_printf3f(current_dq_temp[0],current_dq_temp[1],electricalAngle());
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
