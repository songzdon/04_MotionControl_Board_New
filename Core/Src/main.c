/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "iwdg.h"
#include "rtc.h"
#include "stm32f4xx_hal_gpio.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "fsmc.h"
#include "motor_control.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "motion_alg.h"
#include "param_storage.h"
#include "key.h"
#include "system_control.h"
#include "drone_door_fsm.h"
#include "led_control.h"
#include "tftlcd.h"
#include "sram.h"
#include "lvgl.h"
#include "lv_port_disp.h"
#include "ui.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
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
static volatile uint32_t init_sequence = 0;
static volatile uint32_t last_iwdg_feed_time = 0;
static volatile uint8_t system_state = 0;
static volatile uint32_t system_error_code = 0;
static volatile uint32_t can_process_counter = 0;
static volatile uint32_t motion_loop_counter = 0;
static volatile uint32_t debug_print_counter = 0;
static volatile bool motor_control_initialized = false;
static volatile bool sensor_detect_initialized = false;
static volatile bool can_comm_initialized = false;
static volatile bool motion_alg_initialized = false;
static volatile bool param_storage_initialized = false;
static volatile uint32_t last_update = 0;
static volatile uint32_t last_ui_update = 0;

extern volatile uint16_t txHead;
extern volatile uint16_t txTail;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static bool Main_IsMotionActive(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile uint32_t exti_irq_count = 0;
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
  MX_CAN1_Init();
  MX_IWDG_Init();
  MX_RTC_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_FSMC_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */

  // 初始化模块化系统
  InitializeModularSystem();

  // 设置按键回调
  KEY_SetEventHandler(KEY_EventHandler);
   
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    uint32_t current_time = HAL_GetTick();
#if SYS_DEBUG_ENABLE
    KEY_Process();              // 按键扫描
    SafetyLight_Update();       // 独立红黄绿安全灯与蜂鸣器
#else
    KEY_Process();              // 按键扫描
    Alg_MotionTask();           // 运动算法更新
    SensorDetect_PollSensors(); // 轮询非中断传感器
    MC_HwTask();                // 电机底层硬件巡检（报警检测）
    EStop_Process();            // UI刷新前先处理急停
    LED_Update();
    SafetyLight_Update();
    ProcessSystemCommands();    // 串口命令处理
    CAN_ProcessIncomingMessages(); // CAN消息处理
    DroneDoorFSM_Process();     // 状态机主循环
    HandleSystemFaults();       // 故障周期检测
    // LCD_Color_Fill 是阻塞式逐像素写屏。运动期间禁止刷新 LCD，确保主循环
    // 持续执行传感器、急停和电机控制；运动结束后再补一次完整 UI 刷新。
    if (!Main_IsMotionActive())
    {
      if(current_time - last_ui_update > 20)
      {
        last_ui_update = current_time;
        lv_timer_handler();
      }

      if (current_time - last_update > 200) {
          last_update = current_time;
          ui_update_data();
      }
    }
#endif
    if (current_time - last_iwdg_feed_time > 500) {
        HAL_IWDG_Refresh(&hiwdg);
        last_iwdg_feed_time = current_time;
    }

    HAL_Delay(1);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

static bool Main_IsMotionActive(void)
{
  for (uint8_t axis = 0; axis < 3; axis++)
  {
    AxisAlg_t *status = Alg_GetAxisStatus(axis);
    if (status && status->state != ALG_STATE_IDLE && status->state != ALG_STATE_ERROR)
    {
      return true;
    }
  }
  return false;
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
