/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
/* PE9 X0 PE10 X1 PE11 X2 PE12 X3 PG5 X4 PG6 X5 PG7 X6 PG8 X7 PG9 X8 PG10 X9*/
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MOTOR1_ENA_Pin GPIO_PIN_3
#define MOTOR1_ENA_GPIO_Port GPIOG
#define MOTOR2_ENA_Pin GPIO_PIN_11
#define MOTOR2_ENA_GPIO_Port GPIOD
#define MOTOR3_ENA_Pin GPIO_PIN_15
#define MOTOR3_ENA_GPIO_Port GPIOF
#define MOTOR1_DIR_Pin GPIO_PIN_2
#define MOTOR1_DIR_GPIO_Port GPIOG
#define MOTOR2_DIR_Pin GPIO_PIN_4
#define MOTOR2_DIR_GPIO_Port GPIOG
#define MOTOR3_DIR_Pin GPIO_PIN_15
#define MOTOR3_DIR_GPIO_Port GPIOA
#define MOTOR1_RIGHT_LIMIT_Pin GPIO_PIN_10
#define MOTOR1_RIGHT_LIMIT_GPIO_Port GPIOE
#define MOTOR1_HOME_SENSOR_Pin GPIO_PIN_9
#define MOTOR1_HOME_SENSOR_GPIO_Port GPIOE
#define DOOR2_SENSOR_OPEN_Pin GPIO_PIN_11
#define DOOR2_SENSOR_OPEN_GPIO_Port GPIOE
#define DOOR2_SENSOR_CLAMP_Pin GPIO_PIN_12
#define DOOR2_SENSOR_CLAMP_GPIO_Port GPIOE
#define DOOR1_SENSOR_OPEN_Pin GPIO_PIN_5
#define DOOR1_SENSOR_OPEN_GPIO_Port GPIOG
#define DOOR1_SENSOR_CLAMP_Pin GPIO_PIN_6
#define DOOR1_SENSOR_CLAMP_GPIO_Port GPIOG 
#define MOTOR1_ALM_Pin GPIO_PIN_7
#define MOTOR1_ALM_GPIO_Port GPIOG
#define MOTOR2_ALM_Pin GPIO_PIN_8
#define MOTOR2_ALM_GPIO_Port GPIOG
#define MOTOR3_ALM_Pin GPIO_PIN_9
#define MOTOR3_ALM_GPIO_Port GPIOG
#define EMERGENCY_STOP_Pin GPIO_PIN_10
#define EMERGENCY_STOP_GPIO_Port GPIOG
#define SENSOR2_EXT_Pin GPIO_PIN_10
#define SENSOR2_EXT_GPIO_Port GPIOC
#define SENSOR3_EXT_Pin GPIO_PIN_11
#define SENSOR3_EXT_GPIO_Port GPIOC
#define SENSOR4_EXT_Pin GPIO_PIN_3
#define SENSOR4_EXT_GPIO_Port GPIOF
#define SENSOR5_EXT_Pin GPIO_PIN_4
#define SENSOR5_EXT_GPIO_Port GPIOF
#define SENSOR6_EXT_Pin GPIO_PIN_5
#define SENSOR6_EXT_GPIO_Port GPIOF
#define SENSOR7_EXT_Pin GPIO_PIN_6
#define SENSOR7_EXT_GPIO_Port GPIOF
#define LED0_Pin GPIO_PIN_7
#define LED0_GPIO_Port GPIOF
#define LED1_Pin GPIO_PIN_8
#define LED1_GPIO_Port GPIOF
#define LED2_Pin GPIO_PIN_9
#define LED2_GPIO_Port GPIOF
#define LED3_Pin GPIO_PIN_10
#define LED3_GPIO_Port GPIOF
#define SAFETY_BUZZER_Pin GPIO_PIN_7
#define SAFETY_BUZZER_GPIO_Port GPIOD
#define SAFETY_GREEN_Pin GPIO_PIN_15
#define SAFETY_GREEN_GPIO_Port GPIOG
#define SAFETY_YELLOW_Pin GPIO_PIN_1
#define SAFETY_YELLOW_GPIO_Port GPIOF
#define SAFETY_RED_Pin GPIO_PIN_2
#define SAFETY_RED_GPIO_Port GPIOF
#define KEY0_Pin GPIO_PIN_0
#define KEY0_GPIO_Port GPIOE
#define KEY1_Pin GPIO_PIN_1
#define KEY1_GPIO_Port GPIOE
#define KEY2_Pin GPIO_PIN_2
#define KEY2_GPIO_Port GPIOE
#define KEY3_Pin GPIO_PIN_3
#define KEY3_GPIO_Port GPIOE
#define KEY4_Pin GPIO_PIN_4
#define KEY4_GPIO_Port GPIOE
#define TFT_BL_Pin GPIO_PIN_7
#define TFT_BL_GPIO_Port GPIOC
#define SPI1_CS_Pin GPIO_PIN_6
#define SPI1_CS_GPIO_Port GPIOA
/* USER CODE BEGIN Private defines */
#define NUM_KEYS 5
#define NUM_SENSORS 10
#define NUM_LEDS 4
extern volatile uint32_t exti_irq_count;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
