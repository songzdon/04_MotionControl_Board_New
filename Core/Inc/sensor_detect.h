/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sensor_detect.h
  * @brief   全部门传感器、原点限位、故障中断检测模块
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

#ifndef __SENSOR_DETECT_H__
#define __SENSOR_DETECT_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
/* 传感器状态枚举 */
typedef enum {
    SENSOR_STATE_NORMAL = 0,
    SENSOR_STATE_TRIGGERED,
} SensorState_t;

/* 传感器类型枚举 */
typedef enum {
    SENSOR_TYPE_DOOR1_CLAMP = 0,  // 门1夹紧传感器
    SENSOR_TYPE_DOOR2_CLAMP,      // 门2夹紧传感器
    SENSOR_TYPE_DOOR1_OPEN,       // 门1到位传感器
    SENSOR_TYPE_DOOR2_OPEN,       // 门2到位传感器
    SENSOR_TYPE_HOME_LIMIT,       // 原点限位传感器（归中左限位）
    SENSOR_TYPE_HOME_RIGHT_LIMIT, // 归中右限位传感器（PC9）
    SENSOR_TYPE_MOTOR1_ALARM,     // 电机1故障报警
    SENSOR_TYPE_MOTOR2_ALARM,     // 电机2故障报警
    SENSOR_TYPE_MOTOR3_ALARM,     // 电机3故障报警
    SENSOR_TYPE_EXT1,             // 扩展碰撞/光电传感器1
    SENSOR_TYPE_EXT2,             // 扩展碰撞/光电传感器2
    SENSOR_TYPE_EXT3,             // 扩展碰撞/光电传感器3
    SENSOR_TYPE_EXT4,             // 扩展碰撞/光电传感器4
    SENSOR_TYPE_EXT5,             // 扩展碰撞/光电传感器5
    SENSOR_TYPE_EXT6,             // 扩展碰撞/光电传感器6
    SENSOR_TYPE_EXT7,             // 扩展碰撞/光电传感器7
    SENSOR_TYPE_EXT8,             // 扩展碰撞/光电传感器8
    SENSOR_TYPE_EXT9,             // 扩展碰撞/光电传感器9
    SENSOR_TYPE_EXT10,            // 扩展碰撞/光电传感器10
    SENSOR_TYPE_COUNT,
    SENSOR_TYPE_UNKNOWN
} SensorType_t;

/* 传感器事件枚举 */
typedef enum {
    SENSOR_EVENT_NONE = 0,
    SENSOR_EVENT_CLAMP,           // 夹紧事件
    SENSOR_EVENT_RELEASE,         // 释放事件
    SENSOR_EVENT_OPEN,            // 打开事件
    SENSOR_EVENT_CLOSE,           // 关闭事件
    SENSOR_EVENT_HOME_FOUND,      // 找到原点
    SENSOR_EVENT_ALARM,           // 报警事件
    SENSOR_EVENT_EXT_TRIGGER      // 扩展传感器触发事件
} SensorEvent_t;

/* 传感器状态结构体 */
typedef struct {
    SensorType_t type;             // 传感器类型
    SensorState_t state;           // 当前状态
    SensorState_t last_state;      // 上次状态（用于边沿检测）
    uint32_t trigger_time;         // 触发时间
    uint32_t debounce_time;        // 防抖时间
    uint32_t count;                // 触发计数
    SensorEvent_t last_event;      // 最后触发的事件
    uint32_t debounce_counter;
    uint32_t pending_since;        // 轮询防抖：候选新状态起始时间戳，0=无待确认
} SensorStatus_t;

/* 门状态结构体 */
typedef struct {
    bool door1_clamped;           // 门1夹紧状态
    bool door1_open;              // 门1打开状态
    bool door2_clamped;           // 门2夹紧状态
    bool door2_open;              // 门2打开状态
    uint32_t door1_clamp_count;   // 门1夹紧计数
    uint32_t door1_open_count;    // 门1打开计数
    uint32_t door2_clamp_count;   // 门2夹紧计数
    uint32_t door2_open_count;    // 门2打开计数
} DoorStatus_t;

/* 电机报警结构体 */
typedef struct {
    bool motor1_alarm;             // 电机1报警
    bool motor2_alarm;             // 电机2报警
    bool motor3_alarm;             // 电机3报警
    uint32_t motor1_alarm_time;    // 电机1报警时间
    uint32_t motor2_alarm_time;    // 电机2报警时间
    uint32_t motor3_alarm_time;    // 电机3报警时间
    uint8_t motor1_alarm_count;    // 电机1报警计数
    uint8_t motor2_alarm_count;    // 电机2报警计数
    uint8_t motor3_alarm_count;    // 电机3报警计数
} AlarmStatus_t;/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* 扩展传感器(E2~E7)总开关：1=启用，0=禁用（新板未接扩展传感器，禁用避免误显示/误触发） */
#define EXT_SENSORS_ENABLED     0

/* 传感器状态定义 */
#define SENSOR_STATE_NORMAL_HIGH   0
#define SENSOR_STATE_NORMAL_LOW    1
#define SENSOR_STATE_TRIGGERED     2

/* 防抖时间定义（毫秒） */
#define SENSOR_DEBOUNCE_TIME      80
#define ALARM_DEBOUNCE_TIME       100
#define SENSOR_PROCESS_TIME     20


/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
#define DOOR1_CLAMP_READ()        !HAL_GPIO_ReadPin(DOOR1_SENSOR_CLAMP_GPIO_Port, DOOR1_SENSOR_CLAMP_Pin)
#define DOOR2_CLAMP_READ()        !HAL_GPIO_ReadPin(DOOR2_SENSOR_CLAMP_GPIO_Port, DOOR2_SENSOR_CLAMP_Pin)
#define DOOR1_OPEN_READ()         HAL_GPIO_ReadPin(DOOR1_SENSOR_OPEN_GPIO_Port, DOOR1_SENSOR_OPEN_Pin)
#define DOOR2_OPEN_READ()         HAL_GPIO_ReadPin(DOOR2_SENSOR_OPEN_GPIO_Port, DOOR2_SENSOR_OPEN_Pin)
#define Z_HOME_READ()             HAL_GPIO_ReadPin(SENSOR_Z_HOME_GPIO_Port, SENSOR_Z_HOME_Pin)
#define HOME_RIGHT_READ()         HAL_GPIO_ReadPin(SENSOR1_EXT_GPIO_Port, SENSOR1_EXT_Pin)  // 归中右限位(PC9)
#define MOTOR1_ALARM_READ()       !HAL_GPIO_ReadPin(MOTOR1_ALM_GPIO_Port, MOTOR1_ALM_Pin)
#define MOTOR2_ALARM_READ()       !HAL_GPIO_ReadPin(MOTOR2_ALM_GPIO_Port, MOTOR2_ALM_Pin)
#define MOTOR3_ALARM_READ()       !HAL_GPIO_ReadPin(MOTOR3_ALM_GPIO_Port, MOTOR3_ALM_Pin)

/* 扩展传感器引脚读取 */
#define SENSOR1_EXT_READ()        HAL_GPIO_ReadPin(SENSOR1_EXT_GPIO_Port, SENSOR1_EXT_Pin)
#define SENSOR2_EXT_READ()        HAL_GPIO_ReadPin(SENSOR2_EXT_GPIO_Port, SENSOR2_EXT_Pin)
#define SENSOR3_EXT_READ()        HAL_GPIO_ReadPin(SENSOR3_EXT_GPIO_Port, SENSOR3_EXT_Pin)
#define SENSOR4_EXT_READ()        HAL_GPIO_ReadPin(SENSOR4_EXT_GPIO_Port, SENSOR4_EXT_Pin)
#define SENSOR5_EXT_READ()        HAL_GPIO_ReadPin(SENSOR5_EXT_GPIO_Port, SENSOR5_EXT_Pin)
#define SENSOR6_EXT_READ()        HAL_GPIO_ReadPin(SENSOR6_EXT_GPIO_Port, SENSOR6_EXT_Pin)
#define SENSOR7_EXT_READ()        HAL_GPIO_ReadPin(SENSOR7_EXT_GPIO_Port, SENSOR7_EXT_Pin)
#define SENSOR8_EXT_READ()        HAL_GPIO_ReadPin(SENSOR8_EXT_GPIO_Port, SENSOR8_EXT_Pin)
#define SENSOR9_EXT_READ()        HAL_GPIO_ReadPin(SENSOR9_EXT_GPIO_Port, SENSOR9_EXT_Pin)
#define SENSOR10_EXT_READ()       HAL_GPIO_ReadPin(SENSOR10_EXT_GPIO_Port, SENSOR10_EXT_Pin)

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/**
 * @brief  初始化传感器检测系统
 * @retval None
 */
void SensorDetect_Init(void);

/**
 * @brief  处理传感器中断事件（在HAL_GPIO_EXTI_Callback中调用）
 * @param  GPIO_Pin: 触发的GPIO引脚
 * @retval None
 */
void SensorDetect_HandleInterrupt(uint16_t GPIO_Pin);

/**
 * @brief  获取传感器状态
 * @param  type: 传感器类型
 * @retval 传感器状态结构体指针
 */
SensorStatus_t* SensorDetect_GetSensorStatus(SensorType_t type);

/**
 * @brief  获取门状态信息
 * @retval 门状态结构体指针
 */
DoorStatus_t* SensorDetect_GetDoorStatus(void);

/**
 * @brief  获取电机报警状态
 * @retval 电机报警结构体指针
 */
AlarmStatus_t* SensorDetect_GetAlarmStatus(void);

/**
 * @brief  重置所有传感器状态
 * @retval None
 */
void SensorDetect_ResetAll(void);

/**
 * @brief  检查门是否夹紧
 * @param  door: 门号 (1-2)
 * @retval true: 夹紧, false: 未夹紧
 */
bool SensorDetect_IsDoorClamped(uint8_t door);

/**
 * @brief  检查门是否打开
 * @param  door: 门号 (1-2)
 * @retval true: 打开, false: 关闭
 */
bool SensorDetect_IsDoorOpen(uint8_t door);

/**
 * @brief  检查原点传感器状态
 * @retval true: 找到原点, false: 未找到原点
 */
bool SensorDetect_IsHomeFound(void);

/**
 * @brief  检查归中右限位传感器状态
 * @retval true: 触发(右限位), false: 未触发
 */
bool SensorDetect_IsHomeRightLimit(void);

/**
 * @brief  检查电机报警状态
 * @param  motor: 电机号 (1-3)
 * @retval true: 有报警, false: 无报警
 */
bool SensorDetect_IsMotorAlarm(uint8_t motor);

/**
 * @brief  获取门夹紧传感器触发计数
 * @param  door: 门号 (1-2)
 * @retval 触发次数
 */
uint32_t SensorDetect_GetDoorClampCount(uint8_t door);

/**
 * @brief  获取门打开传感器触发计数
 * @param  door: 门号 (1-2)
 * @retval 触发次数
 */
uint32_t SensorDetect_GetDoorOpenCount(uint8_t door);

/**
 * @brief  获取电机报警次数
 * @param  motor: 电机号 (1-3)
 * @retval 报警次数
 */
uint32_t SensorDetect_GetMotorAlarmCount(uint8_t motor);

/**
 * @brief  清除门传感器计数
 * @param  door: 门号 (1-2), 0表示清除所有门计数
 * @retval None
 */
void SensorDetect_ClearDoorCount(uint8_t door);

/**
 * @brief  清除电机报警计数
 * @param  motor: 电机号 (1-3), 0表示清除所有电机报警计数
 * @retval None
 */
void SensorDetect_ClearAlarmCount(uint8_t motor);

/**
 * @brief  打印传感器状态信息
 * @retval None
 */
void SensorDetect_PrintStatus(void);

/**
 * @brief  检查扩展传感器触发状态
 * @param  ext_num: 扩展传感器编号 (1-8)
 * @retval true: 已触发(低电平), false: 未触发(高电平)
 */
bool SensorDetect_IsExtTriggered(uint8_t ext_num);

/**
 * @brief  打印门状态信息
 * @retval None
 */
void SensorDetect_PrintDoorStatus(void);

/**
 * @brief  打印报警状态信息
 * @retval None
 */
void SensorDetect_PrintAlarmStatus(void);

void SensorDetect_PollSensors(void);
/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_DETECT_H__ */