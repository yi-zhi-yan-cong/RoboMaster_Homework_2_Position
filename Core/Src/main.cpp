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
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "HW_can.hpp"
#include "GM6020.hpp"
#include "PID.hpp"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846 //不知道为什么识别不了M_PI……我自己定义一个吧
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint32_t tick;  //全局变量tick，当前时间
extern GM6020 motors[7];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

float normalize(float angel_error);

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
  MX_CAN1_Init();
  MX_TIM6_Init();
  MX_SPI1_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  MX_CAN2_Init();
  MX_TIM10_Init();
  MX_USART6_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  CanFilter_Init(&hcan1);
  HAL_CAN_Start(&hcan1);  // 启动CAN
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);  // 启动接收中断
  HAL_TIM_Base_Start_IT(&htim6);


  PidParams current_pidparams;
  current_pidparams.kp = 0.0004f;
  current_pidparams.ki = 0.1f;
  current_pidparams.kd = 0.000001f;
  current_pidparams.integral_limit = 10.0f;
  current_pidparams.output_limit = 2.0f;
  Pid current_PID(current_pidparams);

  PidParams position_pidparams;
  position_pidparams.kp = 50.0f;
  position_pidparams.ki = 0.0f;
  position_pidparams.kd = 1.0f;
  position_pidparams.integral_limit = 1000.0f;
  position_pidparams.output_limit = 2000.0f;
  Pid position_PID(position_pidparams);

  float start_position[3] = {M_PI * 7.0f / 6.0f, M_PI / 3.0f, M_PI / 4.0f};
  float end_position[3] = {M_PI * 5.0f / 6.0f, M_PI * 2.0f / 3.0f, M_PI};

  int count;




  /* USER CODE END 2 */



  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    for(count = 0; count < 3; count ++){
      motors[0].move_position(position_PID, current_PID, start_position[count], 0.01);
      motors[0].move_position(position_PID, current_PID, end_position[count], 0.01);
  

      HAL_Delay(1);
    }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void  HAL_TIM_PeriodElapsedCallback (TIM_HandleTypeDef   *htim) {
  if (htim->Instance == TIM6) {	
    tick ++;    //产生0.5ms的中断，每0.5mstick加1
  }
}
void GM6020::move_position(Pid PID_angle, Pid PID_current, float expect_angle, float expect_error)
{
    uint32_t start_tick = tick;  // 记录起始时间
    uint32_t limit_tick = 10000;  // 极限时间：5秒
    uint32_t last_tick = tick;    // 上一次更新时间
    bool arrived = false;         // 标记是否到达目标位置

    while (1) {
        // 等待固定时间间隔，防止过快轮询
        while (tick - last_tick <= 2);

        // 防止超时，5秒后跳出循环
        if ((tick - start_tick) * 2 > limit_tick) {
            break;
        }

        // 获取当前位置和速度
        float angle = this->angle();  // 当前角度
        float vel = this->vel();      // 当前速度

        // 计算角度误差并归一化
        float angle_error = normalize(expect_angle - angle);

        // 如果误差小于设定的误差范围，认为已经到达目标位置
        if (fabs(angle_error) <= expect_error) {
            arrived = true;
        }

        // 获取实际时间间隔 (单位: 秒)
        float dt = (tick - last_tick) * 0.0005f;  // 每个tick增加0.5ms，转换为秒单位

        // 计算期望速度
        float expect_vel = PID_angle.pidCalc(angle_error, 0, dt);  // 计算目标速度（通过位置PID）


        
        // 计算速度控制输出
        float output = PID_current.pidCalc(expect_vel, vel, dt);  // 通过速度PID计算控制信号

        // 输出控制信号
        this->setInput(output);  // 设置控制输入（电机驱动信号）

        // 将控制数据编码为CAN数据
        uint8_t can_data[8];
        if (!this->encode(can_data)) {
            Error_Handler();  // 错误处理
        }

        // 通过CAN发送控制指令
        CAN_Send_Msg(&hcan1, can_data, this->txId(), 8);

        // 如果已经到达目标位置，则跳出循环
        if (arrived) {
           break;
        }

        // 更新上次更新时间
        last_tick = tick;
    }

    PID_angle.reset();
    PID_current.reset();
    // 等待电机停稳，避免电机过早执行下一动作
    uint32_t t = tick;
    while ((tick - t) * 2 < 1000);  // 延时2秒后再进行下一步操作
}



float normalize(float angel_error)
{
  float temp = angel_error;

  while(temp > M_PI)
    temp = temp - 2 * M_PI;
  while (temp < -M_PI)
    temp = temp + 2 * M_PI;

  return temp;
}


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


