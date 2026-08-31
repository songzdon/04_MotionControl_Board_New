/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motor_control.h
  * @brief   三轴电机底层硬件驱动封装模块
  *          纯硬件驱动层，无任何运动算法，仅提供硬件原子接口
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

#ifndef __MOTOR_CONTROL_H__
#define __MOTOR_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include "tim.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* 底层硬件状态枚举 */
typedef enum {
    MOTOR_HW_STOP = 0,
    MOTOR_HW_RUN,
} MotorHwState_t;

/* 底层硬件句柄结构体 */
typedef struct {
    int64_t pulse_count;        // 64位脉冲计数，防止溢出
    bool direction;            // 方向状态
    bool alarm;                // 故障标志
    MotorHwState_t state;      // 硬件状态
    uint16_t current_pps;       // 当前PPS速度
    uint32_t last_update_time;  // 上次更新时间
} MotorHwHandle_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* 电机通道定义 */
#define MOTOR1_CHANNEL    1
#define MOTOR2_CHANNEL    2
#define MOTOR3_CHANNEL    3

/* 硬件参数宏定义 */
#define MOTOR_FULL_STEP_PER_ROT    300U
//#define MOTOR_PULSE_PER_ROT        2000U  // 根据DM3522拨码修改PPR
#define MOTOR_MAX_PPS              50000UL

/* TIM 计数基准频率（Hz）：PSC=167 时 TIM 计数时钟 1MHz，ARR=1MHz/pps-1 */
#define MOTOR_TIM_CNT_FREQ_HZ      1000000UL
/* TIM 16位自动重装载上限（ARR 最大值） */
#define MOTOR_TIM_ARR_MAX          65535U

/* TIM硬件固定参数（复用tim.c配置） */
#define MOTOR_TIM_PRESCALER        167U
#define MOTOR_TIM_PERIOD           999U

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* 电机宏定义 */
#define MOTOR_SET_DIR(motor, dir)  HAL_GPIO_WritePin(motor##_DIR_GPIO_Port, motor##_DIR_Pin, \
                                                   ((dir) != true) ? GPIO_PIN_RESET : GPIO_PIN_SET)

/* 电机PWM控制宏（底层硬件接口） */
#define MOTOR_PWM_START(motor)     PWM_Start(motor)
#define MOTOR_PWM_STOP(motor)      PWM_Stop(motor)

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/**
 * @brief  初始化电机底层硬件系统
 * @retval None
 */
void MC_Init(void);

/**
 * @brief  底层硬件轮询任务（应在主循环中调用）
 * @retval None
 */
void MC_HwTask(void);

/**
 * @brief  设置电机方向
 * @param  motor: 电机通道 (1-3)
 * @param  direction: 电机方向 (true=正向, false=反向)
 * @retval None
 */
void MC_SetDir(uint8_t motor, bool direction);

/**
 * @brief  设置电机PPS速度（脉冲频率）
 * @param  motor: 电机通道 (1-3)
 * @param  pps: 目标PPS速度 (0-200000)
 * @retval None
 */
void MC_SetPPS(uint8_t motor, uint32_t pps);

/**
 * @brief  启动电机脉冲输出
 * @param  motor: 电机通道 (1-3)
 * @param  direction: 电机方向 (true=正向, false=反向)
 * @param  pps: 初始PPS速度
 * @retval None
 */
void MC_StartPulse(uint8_t motor, bool direction, uint32_t pps);

/**
 * @brief  停止电机脉冲输出（保持ENA使能锁轴）
 * @param  motor: 电机通道 (1-3)
 * @retval None
 */
void MC_StopPulse(uint8_t motor);

/**
 * @brief  获取电机硬件状态
 * @param  motor: 电机通道 (1-3)
 * @retval 硬件状态结构体指针
 */
MotorHwHandle_t* MC_GetHwStatus(uint8_t motor);

/**
 * @brief  获取电机硬件脉冲坐标（只读）
 * @param  motor: 电机通道 (1-3)
 * @retval 脉冲坐标（64位有符号整数）
 */
int64_t MC_GetHwPos(uint8_t motor);

/**
 * @brief  清除电机硬件脉冲坐标
 * @param  motor: 电机通道 (1-3)
 * @retval None
 */
void MC_ClearHwPos(uint8_t motor);

/**
 * @brief  脉冲计数中断处理函数（在TIM_PWM_PulseFinishedCallback中调用）
 * @param  motor: 电机通道 (0-2)
 * @param  direction: 脉冲方向 (true=正向, false=反向)
 * @retval None
 */
void MC_PulseIRQ_UpdatePos(uint8_t motor, bool direction);
/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_CONTROL_H__ */