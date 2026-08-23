/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : led_control.c
  * @brief          : LED control implementation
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
#include "led_control.h"
#include "drone_door_fsm.h"
#include "sensor_detect.h"
#include "motor_control.h"
#include "motion_alg.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
static uint32_t last_led_time = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void LED_On(uint16_t pin, GPIO_TypeDef* port);
static void LED_Off(uint16_t pin, GPIO_TypeDef* port);
static void LED_BlinkSlow(uint16_t pin, GPIO_TypeDef* port);
static void LED_BlinkFast(uint16_t pin, GPIO_TypeDef* port);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/**
  * @brief  设置所有LED状态
  * @param  state: 0=全部熄灭, 1=全部点亮
  * @retval None
  */
void LED_SetAll(uint8_t state)
{
    if (state) {
        HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);
    }
}

/**
  * @brief  更新LED指示状态（周期调用，建议50ms间隔）
  * @note   根据系统状态自动更新LED0~LED3的亮灭/闪烁模式
  * @retval None
  */
void LED_Update(void)
{
    static uint32_t last_update = 0;
    uint32_t now = HAL_GetTick();

    if (now - last_update < 50) return;
    last_update = now;

    // 获取系统状态
    SystemState_t fsm_state = DroneDoorFSM_GetCurrentState();
    bool estop = DroneDoorFSM_CheckEmergencyStop();
    
    // 获取各轴状态
    AxisAlg_t* axis0 = Alg_GetAxisStatus(0);
    AxisAlg_t* axis1 = Alg_GetAxisStatus(1);
    AxisAlg_t* axis2 = Alg_GetAxisStatus(2);
    
    // 获取报警状态
    AlarmStatus_t* alarm = SensorDetect_GetAlarmStatus();

    // ---------- LED0：归中推杆 ----------
    if (axis0) {
        if (axis0->alarm || alarm->motor1_alarm) {
            LED_BlinkFast(LED0_Pin, LED0_GPIO_Port);  // 如果电机1故障则快闪
        } else if (axis0->state == ALG_STATE_RUNNING || 
                   axis0->state == ALG_STATE_ACCELERATING || 
                   axis0->state == ALG_STATE_DECELERATING) {
            LED_BlinkSlow(LED0_Pin, LED0_GPIO_Port);  // 如果电机1运动中则慢闪
        } else if (axis0->state == ALG_STATE_IDLE) {
            LED_On(LED0_Pin, LED0_GPIO_Port);  // 如果电机1空闲则长亮
        } else {
            LED_Off(LED0_Pin, LED0_GPIO_Port);
        }
    }

    // ---------- LED1：左舱门 ----------
    if (axis1) {
        if (axis1->alarm || alarm->motor2_alarm) {
            LED_BlinkFast(LED1_Pin, LED1_GPIO_Port);
        } else if (axis1->state == ALG_STATE_RUNNING || 
                   axis1->state == ALG_STATE_ACCELERATING || 
                   axis1->state == ALG_STATE_DECELERATING) {
            LED_BlinkSlow(LED1_Pin, LED1_GPIO_Port);
        } else if (axis1->state == ALG_STATE_IDLE) {
            LED_On(LED1_Pin, LED1_GPIO_Port);
        } else {
            LED_Off(LED1_Pin, LED1_GPIO_Port);
        }
    }

    // ---------- LED2：右舱门 ----------
    if (axis2) {
        if (axis2->alarm || alarm->motor3_alarm) {
            LED_BlinkFast(LED2_Pin, LED2_GPIO_Port);
        } else if (axis2->state == ALG_STATE_RUNNING || 
                   axis2->state == ALG_STATE_ACCELERATING || 
                   axis2->state == ALG_STATE_DECELERATING) {
            LED_BlinkSlow(LED2_Pin, LED2_GPIO_Port);
        } else if (axis2->state == ALG_STATE_IDLE) {
            LED_On(LED2_Pin, LED2_GPIO_Port);
        } else {
            LED_Off(LED2_Pin, LED2_GPIO_Port);
        }
    }

    // ---------- LED3：系统健康 ----------
    // 常亮 = 正常，快闪 = 故障或急停
    if (estop || fsm_state == SYS_STATE_FAULT) {
        LED_BlinkFast(LED3_Pin, LED3_GPIO_Port);
    } else {
        LED_On(LED3_Pin, LED3_GPIO_Port);
    }
}

/**
 * @brief 更新独立安全灯和蜂鸣器
 * @note 三色灯只常亮/熄灭；故障或急停时蜂鸣器按250ms间歇鸣叫；输出高电平有效
 */
void SafetyLight_Update(void)
{
    static uint32_t buzzer_tick = 0;
    static bool buzzer_on = false;
    uint32_t now = HAL_GetTick();
    SystemState_t state = DroneDoorFSM_GetCurrentState();
    bool fault_active = DroneDoorFSM_CheckEmergencyStop() || (state == SYS_STATE_FAULT);

    if((now - last_led_time) < 60)   return;
    
    last_led_time = now;

    if(state == SYS_STATE_IDLE) {
        HAL_GPIO_WritePin(SAFETY_GREEN_GPIO_Port, SAFETY_GREEN_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(SAFETY_YELLOW_GPIO_Port, SAFETY_YELLOW_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SAFETY_RED_GPIO_Port, SAFETY_RED_Pin, GPIO_PIN_SET);
    }
    else if (fault_active) {
        HAL_GPIO_WritePin(SAFETY_GREEN_GPIO_Port, SAFETY_GREEN_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SAFETY_YELLOW_GPIO_Port, SAFETY_YELLOW_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SAFETY_RED_GPIO_Port, SAFETY_RED_Pin, GPIO_PIN_RESET);
    }
    else if (state == SYS_STATE_HOMING || state == SYS_STATE_DOOR_OPENING ||
             state == SYS_STATE_DOOR_OPEN_WAIT ||
             state == SYS_STATE_HOME_CENTERING || state == SYS_STATE_HOME_ACK_WAIT ||
             state == SYS_STATE_HOME_FAILED_WAIT || state == SYS_STATE_DOOR_CLOSING ||
             state == SYS_STATE_DEBUG) {
        HAL_GPIO_WritePin(SAFETY_GREEN_GPIO_Port, SAFETY_GREEN_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SAFETY_YELLOW_GPIO_Port, SAFETY_YELLOW_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(SAFETY_RED_GPIO_Port, SAFETY_RED_Pin, GPIO_PIN_SET);
    }
    else {
        HAL_GPIO_WritePin(SAFETY_GREEN_GPIO_Port, SAFETY_GREEN_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SAFETY_YELLOW_GPIO_Port, SAFETY_YELLOW_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SAFETY_RED_GPIO_Port, SAFETY_RED_Pin, GPIO_PIN_SET);
    }

    /* 蜂鸣器：故障/急停时 250ms 间歇鸣叫（PD7 高电平触发） */
    if (fault_active) {
        if (now - buzzer_tick >= 250) {
            buzzer_tick = now;
            buzzer_on = !buzzer_on;
            HAL_GPIO_WritePin(SAFETY_BUZZER_GPIO_Port, SAFETY_BUZZER_Pin,
                              buzzer_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
    } else {
        buzzer_on = false;
        HAL_GPIO_WritePin(SAFETY_BUZZER_GPIO_Port, SAFETY_BUZZER_Pin, GPIO_PIN_RESET);
    }
}

static void LED_On(uint16_t pin, GPIO_TypeDef* port)
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

/**
 * @brief  获取指定LED的当前电平状态
 * @param  led_num: LED编号 (0-3)
 * @retval true: 点亮, false: 熄灭
 */
bool LED_GetState(uint8_t led_num)
{
    switch (led_num) {
        case 0: return (HAL_GPIO_ReadPin(LED0_GPIO_Port, LED0_Pin) == GPIO_PIN_RESET);
        case 1: return (HAL_GPIO_ReadPin(LED1_GPIO_Port, LED1_Pin) == GPIO_PIN_RESET);
        case 2: return (HAL_GPIO_ReadPin(LED2_GPIO_Port, LED2_Pin) == GPIO_PIN_RESET);
        case 3: return (HAL_GPIO_ReadPin(LED3_GPIO_Port, LED3_Pin) == GPIO_PIN_RESET);
        default: return false;
    }
}


static void LED_Off(uint16_t pin, GPIO_TypeDef* port)
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
}

static void LED_BlinkSlow(uint16_t pin, GPIO_TypeDef* port)
{
    uint32_t state = (HAL_GetTick() / 250) % 2;
    HAL_GPIO_WritePin(port, pin, state ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void LED_BlinkFast(uint16_t pin, GPIO_TypeDef* port)
{
    uint32_t state = (HAL_GetTick() / 50) % 2;
    HAL_GPIO_WritePin(port, pin, state ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/