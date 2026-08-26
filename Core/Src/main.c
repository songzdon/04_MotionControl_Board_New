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
#include "spi.h"
#include "motor_control.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "motion_alg.h"
#include "center_fsm.h"
#include "param_storage.h"
#include "key.h"
#include "system_control.h"
#include "drone_door_fsm.h"
#include "led_control.h"
#include "task_sched.h"
#include "tftlcd.h"
#include "lvgl.h"
#include "lv_port_disp.h"
#include "ui/app.h"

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
/* UI 刷新周期由调度表(TaskSched 100ms)统一控制，不再用主循环局部时间门 */

extern volatile uint16_t txHead;
extern volatile uint16_t txTail;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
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
  MX_SPI1_Init();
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

  /* 周期任务注册表：时间门统一由调度表管理（集中式调度）
   *  - 实时任务（EStop/串口/CAN/FSM/归中）不注册，主循环每周期直接调用
   *  - 周期任务按下方周期分时执行；周期=原各函数内部门（HandleSystemFaults 由
   *    500ms 提速到 200ms，SafetyLight 与 LED 对齐 50ms） */
  TaskSched_Init();
#if SYS_DEBUG_ENABLE
  TaskSched_Register(KEY_Process, 10);            /* 按键扫描 */
  TaskSched_Register(SafetyLight_Update, 50);     /* 独立安全灯/蜂鸣器 */
#else
  TaskSched_Register(SensorDetect_PollSensors, 5);   /* 非中断传感器轮询 */
  TaskSched_Register(KEY_Process, 10);               /* 按键扫描 */
  TaskSched_Register(Alg_MotionTask, 10);            /* 运动算法 */
  TaskSched_Register(MC_HwTask, 10);                 /* 电机底层巡检 */
  TaskSched_Register(LED_Update, 50);                /* LED 指示 */
  TaskSched_Register(SafetyLight_Update, 50);        /* 独立安全灯/蜂鸣器 */
  TaskSched_Register(App_Refresh, 100);              /* UI 刷新 */
  TaskSched_Register(HandleSystemFaults, 200);       /* 故障周期检测 */
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    uint32_t current_time = HAL_GetTick();

#if SYS_DEBUG_ENABLE
    /* 调试模式：仅按键 + 安全灯（经调度表），不执行业务流程 */
    TaskSched_Run();
#else
    /* ===== 实时任务：每周期必须执行，无需时间判断 ===== */
    EStop_Process();                 /* 急停消抖状态机（最高优先级） */
    ProcessSystemCommands();         /* 串口命令（有数据才处理） */
    CAN_ProcessIncomingMessages();   /* CAN 消息（有消息才处理） */
    DroneDoorFSM_Process();          /* 系统状态机（超时/完成检测依赖 tick） */
    CenterFSM_Process();             /* 归中状态机（阶段超时/位置同步） */

    /* ===== 周期任务：集中式调度表统一分时 ===== */
    TaskSched_Run();
#endif

    /* ===== 喂狗：独立保留，安全关键，不受调度表影响 ===== */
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
