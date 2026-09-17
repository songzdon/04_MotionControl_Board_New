/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motor_control.c
  * @brief   三轴电机底层硬件驱动实现
  *          纯硬件驱动层，无任何运动算法，仅提供硬件原子接口
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no software comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor_control.h"
#include "sensor_detect.h"
#include "stm32_hal_legacy.h"
#include "stm32f407xx.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_tim.h"
#include <string.h>
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 电机硬件状态数组 */
static MotorHwHandle_t motorHwStatus[3] = {0};

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* 用户代码段 - 私有变量 */
// static uint32_t motor_control_timer = 0;
// static uint32_t motor_control_timer_used = 0;
static uint32_t motor_control_last_update = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* 内部函数声明 */
static void MC_UpdatePPS(uint8_t motor, uint32_t pps);

/* USER CODE END PFP */

/* Exported functions implementation ------------------------------------------*/
/**
 * @brief  初始化电机底层硬件系统
 */
void MC_Init(void)
{
    // 初始化所有电机硬件状态
    for(uint8_t i = 0; i < 3; i++)
    {
        motorHwStatus[i].state = MOTOR_HW_STOP;
        motorHwStatus[i].direction = true;
        motorHwStatus[i].alarm = false;
        motorHwStatus[i].current_pps = 0;
        motorHwStatus[i].pulse_count = 0;
        motorHwStatus[i].last_update_time = HAL_GetTick();
        MC_SetDir(i+1, true);
    }
    PWM_Stop(1);
    PWM_Stop(2);
    PWM_Stop(3);
    motor_control_last_update = HAL_GetTick();
    printf("Motor Control Hardware Layer Initialized\r\n");
}

/**
 * @brief  底层硬件轮询任务
 */
void MC_HwTask(void)
{
    uint32_t current_time = HAL_GetTick();
    
    // 控制周期10ms
    if(current_time - motor_control_last_update >= 10)
    {
        motor_control_last_update = current_time;
        
        for(uint8_t i = 0; i < 3; i++)
        {
            // 更新每个电机的状态
            MotorHwHandle_t* motor = &motorHwStatus[i];
            
            // 检查故障状态
            motor->alarm = SensorDetect_IsMotorAlarm(i + 1);
            
            if(motor->alarm && motor->state == MOTOR_HW_RUN)
            {
                // 报警触发
                MC_StopPulse(i + 1);
                printf("Motor %d ALARM! Stopping pulse output.\r\n", i + 1);
            }
            
            // 更新上次处理时间
            motor->last_update_time = current_time;
        }
    }
}

/**
 * @brief  设置电机方向
 * @param  motor: 电机通道 (1-3)
 * @param  direction: 电机方向 (true=正向, false=反向)
 */
void MC_SetDir(uint8_t motor, bool direction)
{
    if(motor < 1 || motor > 3) return;
    
    MotorHwHandle_t* motor_hw = &motorHwStatus[motor - 1];
    motor_hw->direction = direction;
    
    if(motor == 1) MOTOR_SET_DIR(MOTOR1, direction);
    if(motor == 2) MOTOR_SET_DIR(MOTOR2, direction);
    if(motor == 3) MOTOR_SET_DIR(MOTOR3, direction);
    
    printf("Motor %d direction set to %s\r\n", motor, direction ? "FORWARD" : "BACKWARD");
}

/**
 * @brief  设置电机PPS速度（脉冲频率）
 * @param  motor: 电机通道 (1-3)
 * @param  pps: 目标PPS速度 (0-200000)
 */
void MC_SetPPS(uint8_t motor, uint32_t pps)
{
    if(motor < 1 || motor > 3) return;
    
    MotorHwHandle_t* motor_hw = &motorHwStatus[motor - 1];
    
    // 限制PPS范围
    if(pps <= 0) 
    {
        MC_StopPulse(motor);          // 停止PWM输出
        motor_hw->current_pps = 0;    // 同步硬件层速度
        return;
    }
    if(pps > MOTOR_MAX_PPS) pps = MOTOR_MAX_PPS;
    
    motor_hw->current_pps = pps;
    
    // 更新PWM频率（通过修改TIM ARR值）
    MC_UpdatePPS(motor, pps);
    
    //printf("Motor %d PPS set to %lu\r\n", motor, pps);
}

/**
 * @brief  启动电机脉冲输出
 * @param  motor: 电机通道 (1-3)
 * @param  direction: 电机方向 (true=正向, false=反向)
 * @param  pps: 初始PPS速度
 */
void MC_StartPulse(uint8_t motor, bool direction, uint32_t pps)
{
    if(motor < 1 || motor > 3) return;
    
    MotorHwHandle_t* motor_hw = &motorHwStatus[motor - 1];
    
    // 检查电机是否处于故障状态
    if(motor_hw->alarm)
    {
        printf("Motor %d in alarm state! Clear alarm first.\r\n", motor);
        return;
    }

    if(motor_hw->state == MOTOR_HW_RUN)
    {
        MOTOR_PWM_STOP(motor);
    }

    // 设置方向与运行状态
    motor_hw->direction = direction;
    motor_hw->state = MOTOR_HW_RUN;
    
    // 设置方向
    MC_SetDir(motor, direction);
    
    // 设置PPS速度
    MC_SetPPS(motor, pps);
    
    // 启动PWM输出
    MOTOR_PWM_START(motor);
    
    //printf("Motor %d started. PPS: %lu, Direction: %s\r\n", motor, pps, direction ? "FORWARD" : "BACKWARD");
}

/**
 * @brief  停止电机脉冲输出（保持ENA使能锁轴）
 * @param  motor: 电机通道 (1-3)
 */
void MC_StopPulse(uint8_t motor)
{
    if(motor < 1 || motor > 3) return;
    
    MotorHwHandle_t* motor_hw = &motorHwStatus[motor - 1];
    
    // 记录停止前状态，用于控制"首次停止才打印"，避免重复停止刷屏
    bool was_running = (motor_hw->state == MOTOR_HW_RUN);
    
    // 无论 state 是否已标记为 STOP，都强制停止 PWM 输出。
    // 原因：state 可能与硬件状态不同步（例如脚本/中断路径先改了 state、
    // 或此前一次停止未真正停掉 PWM），若此处因 state==STOP 提前返回，
    // 将导致"按下停止却停不掉电机"。HAL_TIM_PWM_Stop 幂等，重复调用无副作用。
    MOTOR_PWM_STOP(motor);
    motor_hw->current_pps = 0;
    motor_hw->state = MOTOR_HW_STOP;
    
    if (was_running) printf("Motor %d pulse output stopped\r\n", motor);
}

/**
 * @brief  获取电机硬件状态
 * @param  motor: 电机通道 (1-3)
 * @retval 硬件状态结构体指针
 */
MotorHwHandle_t* MC_GetHwStatus(uint8_t motor)
{
    if(motor < 1 || motor > 3) return NULL;
    return &motorHwStatus[motor - 1];
}

/**
 * @brief  获取电机硬件脉冲坐标（只读）
 * @param  motor: 电机通道 (1-3)
 * @retval 脉冲坐标（64位有符号整数）
 */
int64_t MC_GetHwPos(uint8_t motor)
{
    if(motor < 1 || motor > 3) return 0;
    return motorHwStatus[motor - 1].pulse_count;
}

/**
 * @brief  清除电机硬件脉冲坐标
 * @param  motor: 电机通道 (1-3)
 */
void MC_ClearHwPos(uint8_t motor)
{
    if(motor < 1 || motor > 3) return;
    motorHwStatus[motor - 1].pulse_count = 0;
    printf("Motor %d position cleared\r\n", motor);
}

/**
 * @brief  脉冲计数中断处理函数（在TIM_PWM_PulseFinishedCallback中调用）
 * @param  motor: 电机通道 (0-2)
 * @param  direction: 脉冲方向 (true=正向, false=反向)
 */
void MC_PulseIRQ_UpdatePos(uint8_t motor, bool direction)
{
    if(motor > 2) return;
    MotorHwHandle_t* motor_hw = &motorHwStatus[motor];
    
    if(direction) motor_hw->pulse_count++;
    else motor_hw->pulse_count--;
}

/* Private functions implementation -----------------------------------------*/
/**
 * @brief  更新PWM频率（通过修改TIM ARR值）
 * @param  motor: 电机通道 (1-3)
 * @param  pps: 目标PPS速度
 */
static void MC_UpdatePPS(uint8_t motor, uint32_t pps)
{
    // 基于固定预分频PSC=167，计数基准1MHz计算ARR值
    uint32_t arr_value = (1000000UL / pps) - 1;
    
    // 限制ARR范围 (16位定时器最大65535) —— 实际最低输出频率约 15.26 PPS
    if(arr_value > 65535) arr_value = 65535;
    if(arr_value < 1) arr_value = 1;
    
    // 计算比较值，确保最小脉冲宽度
    uint32_t compare = arr_value / 2;
    if(compare == 0) compare = 1;

    /* 关于 CNT 同步（重要）：
     * 三个脉冲定时器均为 AutoReloadPreload=ENABLE，PSC/ARR 写入先进预装载寄存器，
     * 在"更新事件"时才生效。而"更新事件"正是脉冲计数中断的来源
     * (HAL_TIM_PeriodElapsedCallback → Alg_UpdatePosition/MC_PulseIRQ_UpdatePos)。
     * 若在脉冲输出运行中改写 CNT：加速阶段 ARR 单调减小，CNT 与尚未生效的新 ARR
     * 比较后会被清零，导致 CNT 永远够不到"当前生效的旧 ARR" → 更新事件不产生 →
     * 位置不涨、电机不动；且命中与否取决于 10ms 写入时刻的计数相位，
     * 现场表现为"有时加减速正常、有时完全不动"。
     * 因此 CNT 同步仅在脉冲输出已停止时执行（保留原意：避免下次启动首个周期过长）。
     * 运行中改频的平滑过渡由 ARR 预装载机制本身保证。
     * 注：用 CR1.CEN 判断真实硬件状态 —— MC_StartPulse() 是先置 RUN、
     * 再调本函数、最后才 PWM_Start，故此处不能只看 motorHwStatus.state。 */
    switch(motor)
    {
        case 1: // TIM3_CH4 (PC9)
            __HAL_TIM_SET_AUTORELOAD(&htim3, arr_value);
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, compare);
            if((TIM3->CR1 & TIM_CR1_CEN) == 0U && TIM3->CNT > arr_value) TIM3->CNT = 0;
            break;
            
        case 2: // TIM8_CH3 (PC8)
            __HAL_TIM_SET_AUTORELOAD(&htim8, arr_value);
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, compare);
            if((TIM8->CR1 & TIM_CR1_CEN) == 0U && TIM8->CNT > arr_value) TIM8->CNT = 0;
            break;
            
        case 3: // TIM4_CH2 (PD13)
            __HAL_TIM_SET_AUTORELOAD(&htim4, arr_value);
            __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, compare);
            if((TIM4->CR1 & TIM_CR1_CEN) == 0U && TIM4->CNT > arr_value) TIM4->CNT = 0;
            break;
    }
}