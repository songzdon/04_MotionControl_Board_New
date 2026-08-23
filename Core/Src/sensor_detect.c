/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    sensor_detect.c
  * @brief   全部门传感器、原点限位、故障中断检测实现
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
#include "sensor_detect.h"
#include "log_system.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

/* USER CODE BEGIN 0 */
static const struct {
    uint16_t pin;
    GPIO_TypeDef* port;
    SensorType_t type;
} ext_sensors[] = {
    { MOTOR1_RIGHT_LIMIT_Pin, MOTOR1_RIGHT_LIMIT_GPIO_Port, SENSOR_TYPE_HOME_RIGHT_LIMIT }, // M1 归中右限位（始终启用）
#if EXT_SENSORS_ENABLED
    { SENSOR2_EXT_Pin, SENSOR2_EXT_GPIO_Port, SENSOR_TYPE_EXT2 },
    { SENSOR3_EXT_Pin, SENSOR3_EXT_GPIO_Port, SENSOR_TYPE_EXT3 },
    { SENSOR4_EXT_Pin, SENSOR4_EXT_GPIO_Port, SENSOR_TYPE_EXT4 },
    { SENSOR5_EXT_Pin, SENSOR5_EXT_GPIO_Port, SENSOR_TYPE_EXT5 },
    { SENSOR6_EXT_Pin, SENSOR6_EXT_GPIO_Port, SENSOR_TYPE_EXT6 },
    { SENSOR7_EXT_Pin, SENSOR7_EXT_GPIO_Port, SENSOR_TYPE_EXT7 }
#endif
};
#define EXT_SENSORS_COUNT (sizeof(ext_sensors) / sizeof(ext_sensors[0]))
/* USER CODE END 0 */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* 门状态结构 */
static DoorStatus_t doorStatus = {0};

/* 电机报警状态结构 */
static AlarmStatus_t alarmStatus = {0};

/* 传感器状态数组 */
static SensorStatus_t sensorStatus[SENSOR_TYPE_COUNT] = {0};

/* 传感器处理定时器 */
static uint32_t sensor_last_update = 0;

/* 用户代码段 - 私有变量 */
static bool sensor_initialized = false;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* 内部函数声明 */
static uint8_t SensorDetect_GetSensorIndex(SensorType_t type);
static SensorType_t SensorDetect_GetSensorType(uint16_t GPIO_Pin);
static bool SensorDetect_IsDebounced(SensorType_t type, uint32_t current_tick);
static void SensorDetect_HandleDoorOpen(uint8_t door, bool openState);
static void SensorDetect_HandleALARM(uint8_t alarm, uint32_t current_tick);
static void SensorDetect_HandleDoorClamp(uint8_t door, bool clampState);
static bool SensorDetect_PollConfirm(SensorStatus_t* sensor, bool raw_triggered, uint32_t tick);
static void SensorDetect_PollDoorOpen(uint8_t door);
static void SensorDetect_PollDoorClamp(uint8_t door);
static void SensorDetect_PollHomeLeft(void);
static void SensorDetect_PollMotorAlarm(uint8_t motor);
/* USER CODE END PFP */

/* Exported functions implementation ------------------------------------------*/
/**
 * @brief  初始化传感器检测系统
 */
void SensorDetect_Init(void)
{
    // 初始化所有传感器状态
    for(uint8_t i = 0; i < SENSOR_TYPE_COUNT; i++)
    {
        sensorStatus[i].type = i;
        sensorStatus[i].state = SENSOR_STATE_NORMAL;
        sensorStatus[i].last_state = false;
        sensorStatus[i].trigger_time = 0;
        sensorStatus[i].debounce_time = SENSOR_DEBOUNCE_TIME;
        sensorStatus[i].count = 0;
        sensorStatus[i].last_event = SENSOR_EVENT_NONE;
        sensorStatus[i].debounce_counter = 0; // 清零防抖计数器
        sensorStatus[i].pending_since = 0;    // 清零待确认计时
    }
    doorStatus.door1_open = false;
    doorStatus.door2_open = false;
    doorStatus.door1_clamped = true;
    doorStatus.door2_clamped = true;
    doorStatus.door1_clamp_count = 0;
    doorStatus.door2_clamp_count = 0;
    doorStatus.door1_open_count = 0;
    doorStatus.door2_open_count = 0;

    // 同步门打开传感器初始状态（中断触发前先读取当前电平，避免丢失开机时已打开的开门状态）
    bool door1_open_state = (DOOR1_OPEN_READ() == GPIO_PIN_RESET);
    bool door2_open_state = (DOOR2_OPEN_READ() == GPIO_PIN_RESET);
    SensorStatus_t* s_open1 = SensorDetect_GetSensorStatus(SENSOR_TYPE_DOOR1_OPEN);
    SensorStatus_t* s_open2 = SensorDetect_GetSensorStatus(SENSOR_TYPE_DOOR2_OPEN);
    if (s_open1) { s_open1->last_state = door1_open_state; }
    if (s_open2) { s_open2->last_state = door2_open_state; }
    doorStatus.door1_open = door1_open_state;
    doorStatus.door2_open = door2_open_state;

    // 同步门夹紧传感器初始状态（避免开机时未夹紧却误报为已夹紧）
    bool door1_clamp_state = DOOR1_CLAMP_READ();
    bool door2_clamp_state = DOOR2_CLAMP_READ();
    SensorStatus_t* c_clamp1 = SensorDetect_GetSensorStatus(SENSOR_TYPE_DOOR1_CLAMP);
    SensorStatus_t* c_clamp2 = SensorDetect_GetSensorStatus(SENSOR_TYPE_DOOR2_CLAMP);
    if (c_clamp1) { c_clamp1->last_state = door1_clamp_state; }
    if (c_clamp2) { c_clamp2->last_state = door2_clamp_state; }
    doorStatus.door1_clamped = door1_clamp_state;
    doorStatus.door2_clamped = door2_clamp_state;

    // 同步原点传感器初始状态（低电平=到位）
    bool z_home_state = (Z_HOME_READ() == GPIO_PIN_RESET);
    SensorStatus_t* s_home = SensorDetect_GetSensorStatus(SENSOR_TYPE_HOME_LIMIT);
    if (s_home) {
        s_home->last_state = z_home_state;
        s_home->state = z_home_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
        s_home->last_event = z_home_state ? SENSOR_EVENT_HOME_FOUND : SENSOR_EVENT_NONE;
    }

    // 同步归中右限位传感器初始状态（PC9，低电平=到位）
    bool home_right_state = (HOME_RIGHT_READ() == GPIO_PIN_RESET);
    SensorStatus_t* s_home_r = SensorDetect_GetSensorStatus(SENSOR_TYPE_HOME_RIGHT_LIMIT);
    if (s_home_r) { s_home_r->last_state = home_right_state; }

    alarmStatus.motor1_alarm = false;
    alarmStatus.motor2_alarm = false;
    alarmStatus.motor3_alarm = false;
    alarmStatus.motor1_alarm_time = 0;
    alarmStatus.motor2_alarm_time = 0;
    alarmStatus.motor3_alarm_time = 0;
    alarmStatus.motor1_alarm_count = 0;
    alarmStatus.motor2_alarm_count = 0;
    alarmStatus.motor3_alarm_count = 0;

    sensor_initialized = true;
    sensor_last_update = HAL_GetTick();
    
    LOG_INI("Sensor Detection System Initialized");
}

/**
 * @brief  处理传感器中断事件
 * @param  GPIO_Pin: 触发的GPIO引脚
 */
void SensorDetect_HandleInterrupt(uint16_t GPIO_Pin)
{
    SensorType_t sensor_type = SensorDetect_GetSensorType(GPIO_Pin);
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(sensor_type);
    uint32_t current_tick = HAL_GetTick();

    if(sensor == NULL || !SensorDetect_IsDebounced(sensor_type, current_tick))
        return;

    bool state_changed = false;
    bool current_state = false;

    switch(sensor_type)
    {
        case SENSOR_TYPE_DOOR1_CLAMP:
            current_state = DOOR1_CLAMP_READ();
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                SensorDetect_HandleDoorClamp(1, current_state);
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_CLAMP : SENSOR_EVENT_RELEASE;
                Log_SensorEvent("DOOR1_CLAMP", 
                               current_state ? "CLAMPED" : "RELEASED",
                               current_state, "GPIO Interrupt");
            }
            break;

        case SENSOR_TYPE_DOOR2_CLAMP:
            current_state = DOOR2_CLAMP_READ();
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                SensorDetect_HandleDoorClamp(2, current_state);
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_CLAMP : SENSOR_EVENT_RELEASE;
                Log_SensorEvent("DOOR2_CLAMP", 
                               current_state ? "CLAMPED" : "RELEASED",
                               current_state, "GPIO Interrupt");
            }
            break;

        case SENSOR_TYPE_DOOR2_OPEN:
            current_state = DOOR2_OPEN_READ() == GPIO_PIN_RESET;
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                SensorDetect_HandleDoorOpen(2, current_state);
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_OPEN : SENSOR_EVENT_CLOSE;
                Log_SensorEvent("DOOR2_OPEN", 
                               current_state ? "OPEN" : "CLOSED",
                               current_state, "GPIO Interrupt");
            }
            break;

        case SENSOR_TYPE_HOME_LIMIT:
            current_state = Z_HOME_READ() == GPIO_PIN_RESET;
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_HOME_FOUND : SENSOR_EVENT_NONE;
                Log_SensorEvent("HOME_LIMIT", 
                               current_state ? "HOME_FOUND" : "RELEASED",
                               current_state, "GPIO Interrupt");
            }
            break;

        case SENSOR_TYPE_MOTOR1_ALARM:
            current_state = MOTOR1_ALARM_READ();
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                if (current_state) {
                    SensorDetect_HandleALARM(1, current_tick);
                    Log_SensorEvent("MOTOR1_ALARM", "ALARM_TRIGGERED",
                                   current_state, "Motor 1 alarm active");
                } else {
                    alarmStatus.motor1_alarm = false;   // 报警释放，清除锁存
                    Log_SensorEvent("MOTOR1_ALARM", "ALARM_CLEARED",
                                   current_state, "Motor 1 alarm released");
                }
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_ALARM : SENSOR_EVENT_NONE;
            }
            break;

        case SENSOR_TYPE_MOTOR2_ALARM:
            current_state = MOTOR2_ALARM_READ();
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                if (current_state) {
                    SensorDetect_HandleALARM(2, current_tick);
                    Log_SensorEvent("MOTOR2_ALARM", "ALARM_TRIGGERED",
                                   current_state, "Motor 2 alarm active");
                } else {
                    alarmStatus.motor2_alarm = false;   // 报警释放，清除锁存
                    Log_SensorEvent("MOTOR2_ALARM", "ALARM_CLEARED",
                                   current_state, "Motor 2 alarm released");
                }
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_ALARM : SENSOR_EVENT_NONE;
            }
            break;

        case SENSOR_TYPE_MOTOR3_ALARM:
            current_state = MOTOR3_ALARM_READ();
            state_changed = (current_state != sensor->last_state);
            if(state_changed) {
                if (current_state) {
                    SensorDetect_HandleALARM(3, current_tick);
                    Log_SensorEvent("MOTOR3_ALARM", "ALARM_TRIGGERED",
                                   current_state, "Motor 3 alarm active");
                } else {
                    alarmStatus.motor3_alarm = false;   // 报警释放，清除锁存
                    Log_SensorEvent("MOTOR3_ALARM", "ALARM_CLEARED",
                                   current_state, "Motor 3 alarm released");
                }
                sensor->state = current_state ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
                sensor->last_event = current_state ? SENSOR_EVENT_ALARM : SENSOR_EVENT_NONE;
            }
            break;

        default:
            // 任何非预期的中断触发
            break;
    }

    if(state_changed) {
        sensor->trigger_time = current_tick;
        sensor->last_state = current_state;
        sensor->count++;
        sensor->debounce_counter = current_tick;
    }
}

/**
 * @brief  获取传感器状态
 * @param  type: 传感器类型
 * @retval 传感器状态结构体指针
 */
SensorStatus_t* SensorDetect_GetSensorStatus(SensorType_t type)
{
    if(type >= 0 && type < SENSOR_TYPE_COUNT)
    {
        return &sensorStatus[type];
    }
    return NULL;
}

/**
 * @brief  获取门状态信息
 * @retval 门状态结构体指针
 */
DoorStatus_t* SensorDetect_GetDoorStatus(void)
{
    return &doorStatus;
}

/**
 * @brief  获取电机报警状态
 * @retval 电机报警结构体指针
 */
AlarmStatus_t* SensorDetect_GetAlarmStatus(void)
{
    return &alarmStatus;
}

/**
 * @brief  检查门是否夹紧
 * @param  door: 门号 (1-2)
 * @retval true: 夹紧, false: 未夹紧
 */
bool SensorDetect_IsDoorClamped(uint8_t door)
{
    if(door == 1)
    {
        return doorStatus.door1_clamped;
    }
    else if(door == 2)
    {
        return doorStatus.door2_clamped;
    }
    return false;
}

/**
 * @brief  检查门是否打开
 * @param  door: 门号 (1-2)
 * @retval true: 打开, false: 关闭
 */
bool SensorDetect_IsDoorOpen(uint8_t door)
{
    if(door == 1)
    {
        return doorStatus.door1_open;
    }
    else if(door == 2)
    {
        return doorStatus.door2_open;
    }
    return false;
}

/**
 * @brief  检查原点传感器状态
 * @retval true: 找到原点, false: 未找到原点
 */
bool SensorDetect_IsHomeFound(void)
{
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(SENSOR_TYPE_HOME_LIMIT);
    return sensor && (sensor->state == SENSOR_STATE_TRIGGERED);
}

/**
 * @brief  检查归中右限位传感器状态
 * @retval true: 触发(右限位), false: 未触发
 */
bool SensorDetect_IsHomeRightLimit(void)
{
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(SENSOR_TYPE_HOME_RIGHT_LIMIT);
    return sensor && (sensor->state == SENSOR_STATE_TRIGGERED);
}

/**
 * @brief  检查电机报警状态
 * @param  motor: 电机号 (1-3)
 * @retval true: 有报警, false: 无报警
 */
bool SensorDetect_IsMotorAlarm(uint8_t motor)
{
    if(motor == 1)
    {
        return alarmStatus.motor1_alarm;
    }
    else if(motor == 2)
    {
        return alarmStatus.motor2_alarm;
    }
    else if(motor == 3)
    {
        return alarmStatus.motor3_alarm;
    }
    return false;
}

/**
 * @brief  检查扩展传感器触发状态
 * @param  ext_num: 扩展传感器编号 (1-8)
 * @retval true: 已触发(低电平), false: 未触发(高电平)
 */
bool SensorDetect_IsExtTriggered(uint8_t ext_num)
{
    if (ext_num < 1 || ext_num > EXT_SENSORS_COUNT) return false;
    uint8_t idx = ext_num - 1;
    /* 读取防抖后的已确认状态，避免把 GPIO 噪声毛刺直接反映到 UI */
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(ext_sensors[idx].type);
    return sensor && (sensor->state == SENSOR_STATE_TRIGGERED);
}

/**
 * @brief  处理门夹紧事件
 * @param  door: 门号 (1-2)
 * @param  clampState: 夹紧状态 (true=release, false=clamp)
 * @retval None
 */
void SensorDetect_HandleDoorClamp(uint8_t door, bool clampState)
{
    if(door == 1)
    {
        doorStatus.door1_clamped = clampState ? true : false;
        if(clampState) doorStatus.door1_clamp_count++;
    }
    else if(door == 2)
    {
        doorStatus.door2_clamped = clampState ? true : false;
        if(clampState) doorStatus.door2_clamp_count++;
    }
}

/**
 * @brief  处理门打开事件
 * @param  door: 门号 (1-2)
 * @param  openState: 打开状态 (true=open, false=closed)
 * @retval None
 */
void SensorDetect_HandleDoorOpen(uint8_t door, bool openState)
{
    if(door == 1)
    {
        doorStatus.door1_open = openState? true : false;
        if(openState) doorStatus.door1_open_count++;
    }
    else if(door == 2)
    {
        doorStatus.door2_open = openState? true : false;
        if(openState) doorStatus.door2_open_count++;
    }
}

/**
 * @brief  处理门电机报警事件
 * @param  alarm: 电机报警号 (1-3)
 * @param  current_tick: 当前时钟周期
 * @retval None
 */
void SensorDetect_HandleALARM(uint8_t alarm, uint32_t current_tick)
{
    if(alarm == 1)
    {
        alarmStatus.motor1_alarm = true;
        alarmStatus.motor1_alarm_time = current_tick;
        alarmStatus.motor1_alarm_count++;
    }
    else if(alarm == 2)
    {
        alarmStatus.motor2_alarm = true;
        alarmStatus.motor2_alarm_time = current_tick;
        alarmStatus.motor2_alarm_count++;
    }
    else if(alarm == 3)
    {
        alarmStatus.motor3_alarm = true;
        alarmStatus.motor3_alarm_time = current_tick;
        alarmStatus.motor3_alarm_count++;
    }
}

/**
 * @brief  重置所有传感器状态
 * @retval None
 */
void SensorDetect_ResetAll(void)
{
    SensorDetect_Init();
}

/**
 * @brief  获取门夹紧传感器触发计数
 * @param  door: 门号 (1-2)
 * @retval 触发次数
 */
uint32_t SensorDetect_GetDoorClampCount(uint8_t door)
{
    if(door == 1)
    {
        return doorStatus.door1_clamp_count;
    }
    else if(door == 2)
    {
        return doorStatus.door2_clamp_count;
    }
    return 0;
}

/**
 * @brief  获取门打开传感器触发计数
 * @param  door: 门号 (1-2)
 * @retval 触发次数
 */
uint32_t SensorDetect_GetDoorOpenCount(uint8_t door)
{
    if(door == 1)
    {
        return doorStatus.door1_open_count;
    }
    else if(door == 2)
    {
        return doorStatus.door2_open_count;
    }
    return 0;
}

/**
 * @brief  获取电机报警次数
 * @param  motor: 电机号 (1-3)
 * @retval 报警次数
 */
uint32_t SensorDetect_GetMotorAlarmCount(uint8_t motor)
{
    if(motor == 1)
    {
        return alarmStatus.motor1_alarm_count;
    }
    else if(motor == 2)
    {
        return alarmStatus.motor2_alarm_count;
    }
    else if(motor == 3)
    {
        return alarmStatus.motor3_alarm_count;
    }
    return 0;
}

/**
 * @brief  清除门传感器计数
 * @param  door: 门号 (1-2), 0表示清除所有门计数
 * @retval None
 */
void SensorDetect_ClearDoorCount(uint8_t door)
{
    if(door == 0)
    {
        // 清除所有门计数
        doorStatus.door1_clamp_count = 0;
        doorStatus.door1_open_count = 0;
        doorStatus.door2_clamp_count = 0;
        doorStatus.door2_open_count = 0;
    }
    else if(door == 1)
    {
        doorStatus.door1_clamp_count = 0;
        doorStatus.door1_open_count = 0;
    }
    else if(door == 2)
    {
        doorStatus.door2_clamp_count = 0;
        doorStatus.door2_open_count = 0;
    }
}

/**
 * @brief  清除电机报警计数
 * @param  motor: 电机号 (1-3), 0表示清除所有电机报警计数
 * @retval None
 */
void SensorDetect_ClearAlarmCount(uint8_t motor)
{
    if(motor == 0)
    {
        // 清除所有电机报警计数
        alarmStatus.motor1_alarm_count = 0;
        alarmStatus.motor2_alarm_count = 0;
        alarmStatus.motor3_alarm_count = 0;
    }
    else if(motor == 1)
    {
        alarmStatus.motor1_alarm_count = 0;
        alarmStatus.motor1_alarm = false;
    }
    else if(motor == 2)
    {
        alarmStatus.motor2_alarm_count = 0;
        alarmStatus.motor2_alarm = false;
    }
    else if(motor == 3)
    {
        alarmStatus.motor3_alarm_count = 0;
        alarmStatus.motor3_alarm = false;
    }
}

/**
 * @brief  打印传感器状态信息
 */
void SensorDetect_PrintStatus(void)
{
    printf("\n=== Sensor Status ===\r\n");
    
    for(uint8_t i = 0; i < SENSOR_TYPE_COUNT; i++)
    {
        SensorStatus_t* sensor = &sensorStatus[i];
        const char* name = "Unknown";
        switch(i)
        {
            case SENSOR_TYPE_DOOR1_CLAMP: name = "Door1 Clamp"; break;
            case SENSOR_TYPE_DOOR2_CLAMP: name = "Door2 Clamp"; break;
            case SENSOR_TYPE_DOOR1_OPEN: name = "Door1 Open"; break;
            case SENSOR_TYPE_DOOR2_OPEN: name = "Door2 Open"; break;
            case SENSOR_TYPE_HOME_LIMIT: name = "Home Left"; break;
            case SENSOR_TYPE_HOME_RIGHT_LIMIT: name = "Home Right"; break;
            case SENSOR_TYPE_MOTOR1_ALARM: name = "Motor1 Alarm"; break;
            case SENSOR_TYPE_MOTOR2_ALARM: name = "Motor2 Alarm"; break;
            case SENSOR_TYPE_MOTOR3_ALARM: name = "Motor3 Alarm"; break;
            case SENSOR_TYPE_EXT1: name = "EXT Sensor 1"; break;
            case SENSOR_TYPE_EXT2: name = "EXT Sensor 2"; break;
            case SENSOR_TYPE_EXT3: name = "EXT Sensor 3"; break;
            case SENSOR_TYPE_EXT4: name = "EXT Sensor 4"; break;
            case SENSOR_TYPE_EXT5: name = "EXT Sensor 5"; break;
            case SENSOR_TYPE_EXT6: name = "EXT Sensor 6"; break;
            case SENSOR_TYPE_EXT7: name = "EXT Sensor 7"; break;
            case SENSOR_TYPE_EXT8: name = "EXT Sensor 8"; break;
            case SENSOR_TYPE_EXT9: name = "EXT Sensor 9"; break;
            case SENSOR_TYPE_EXT10: name = "EXT Sensor 10"; break;
        }
        printf("Sensor %d (%s):\r\n", i + 1, name);
        printf("  State: %d\r\n", sensor->state);
        printf("  Last Event: %d\r\n", sensor->last_event);
        printf("  Trigger Count: %lu\r\n", (unsigned long)sensor->count);
        printf("  Trigger Time: %lu ms\r\n", (unsigned long)sensor->trigger_time);
        printf("\r\n");
    }
    
    printf("=====================\r\n");
}

/**
 * @brief  打印门状态信息
 */
void SensorDetect_PrintDoorStatus(void)
{
    printf("\n=== Door Status ===\r\n");
    printf("Door 1:\r\n");
    printf("  Clamp: %s\r\n", doorStatus.door1_clamped ? "CLAMPED" : "RELEASED");
    printf("  Open: %s\r\n", doorStatus.door1_open ? "OPEN" : "CLOSED");
    printf("  Clamp Count: %lu\r\n", (unsigned long)doorStatus.door1_clamp_count);
    printf("  Open Count: %lu\r\n", (unsigned long)doorStatus.door1_open_count);
    printf("Door 2:\r\n");
    printf("  Clamp: %s\r\n", doorStatus.door2_clamped ? "CLAMPED" : "RELEASED");
    printf("  Open: %s\r\n", doorStatus.door2_open ? "OPEN" : "CLOSED");
    printf("  Clamp Count: %lu\r\n", (unsigned long)doorStatus.door2_clamp_count);
    printf("  Open Count: %lu\r\n", (unsigned long)doorStatus.door2_open_count);
    printf("===================\r\n");
}

/**
 * @brief  打印报警状态信息
 */
void SensorDetect_PrintAlarmStatus(void)
{
    printf("\n=== Alarm Status ===\r\n");
    printf("Motor 1: %s (Count: %u, Time: %lu ms)\r\n", 
           alarmStatus.motor1_alarm ? "ALARM" : "NORMAL", 
           alarmStatus.motor1_alarm_count, (unsigned long)alarmStatus.motor1_alarm_time);
    printf("Motor 2: %s (Count: %u, Time: %lu ms)\r\n", 
           alarmStatus.motor2_alarm ? "ALARM" : "NORMAL", 
           alarmStatus.motor2_alarm_count, (unsigned long)alarmStatus.motor2_alarm_time);
    printf("Motor 3: %s (Count: %u, Time: %lu ms)\r\n", 
           alarmStatus.motor3_alarm ? "ALARM" : "NORMAL", 
           alarmStatus.motor3_alarm_count, (unsigned long)alarmStatus.motor3_alarm_time);
    printf("===================\r\n");
}

/**
 * @brief  根据传感器类型获取索引
 * @param  type: 传感器类型
 * @retval 索引值 (0-3)
 */
// 声明为static inline以避免未使用警告
static inline __attribute__((always_inline)) uint8_t SensorDetect_GetSensorIndex(SensorType_t type)
{
    if(type >= 0 && type < SENSOR_TYPE_COUNT)
    {
        return (uint8_t)type;
    }
    return 255; // 无效索引
}

static bool SensorDetect_IsDebounced(SensorType_t type, uint32_t current_tick)
{
    uint8_t index = SensorDetect_GetSensorIndex(type);
    if(index == 255)
    {
        return false;
    }

    uint32_t elapsed = current_tick - sensorStatus[index].debounce_counter;
    if(elapsed < sensorStatus[index].debounce_time)
    {
        return false;
    }
    sensorStatus[index].debounce_counter = current_tick;
    return true;
}

/**
 * @brief  轮询防抖确认
 * @note   原始电平与已确认状态不一致时启动计时，持续稳定 debounce_time 后才确认翻转，
 *         从根本上消除轮询采样对长线噪声的欠采样毛刺。
 * @param  sensor         传感器状态指针
 * @param  raw_triggered  当前原始电平是否为触发电平
 * @param  tick           当前毫秒时间戳
 * @retval true = 本次调用确认发生翻转（sensor->state/last_state/count 已更新）
 */
static bool SensorDetect_PollConfirm(SensorStatus_t* sensor, bool raw_triggered, uint32_t tick)
{
    bool confirmed = (sensor->state == SENSOR_STATE_TRIGGERED);

    /* 原始电平与已确认状态一致：稳定，取消待确认计时 */
    if (raw_triggered == confirmed)
    {
        sensor->pending_since = 0;
        return false;
    }

    /* 首次观察到不一致：开始计时 */
    if (sensor->pending_since == 0)
    {
        sensor->pending_since = tick;
        return false;
    }

    /* 不一致持续超过防抖时间：确认翻转 */
    if (tick - sensor->pending_since >= sensor->debounce_time)
    {
        sensor->pending_since = 0;
        sensor->state = raw_triggered ? SENSOR_STATE_TRIGGERED : SENSOR_STATE_NORMAL;
        sensor->last_state = raw_triggered;
        sensor->last_event = SENSOR_EVENT_NONE;
        sensor->trigger_time = tick;
        sensor->count++;
        return true;
    }

    return false;
}

/**
 * @brief  根据GPIO引脚确定传感器类型
 * @param  GPIO_Pin: GPIO引脚
 * @retval 传感器类型
 */
static SensorType_t SensorDetect_GetSensorType(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == DOOR1_SENSOR_CLAMP_Pin)
    {
        return SENSOR_TYPE_DOOR1_CLAMP;
    }
    else if(GPIO_Pin == DOOR2_SENSOR_CLAMP_Pin)
    {
        return SENSOR_TYPE_DOOR2_CLAMP;
    }
    else if(GPIO_Pin == DOOR1_SENSOR_OPEN_Pin)
    {
        return SENSOR_TYPE_DOOR1_OPEN;
    }
    else if(GPIO_Pin == DOOR2_SENSOR_OPEN_Pin)
    {
        return SENSOR_TYPE_DOOR2_OPEN;
    }
    else if(GPIO_Pin == MOTOR1_HOME_SENSOR_Pin)
    {
        return SENSOR_TYPE_HOME_LIMIT;
    }
    else if(GPIO_Pin == MOTOR1_ALM_Pin)
    {
        return SENSOR_TYPE_MOTOR1_ALARM;
    }
    else if(GPIO_Pin == MOTOR2_ALM_Pin)
    {
        return SENSOR_TYPE_MOTOR2_ALARM;
    }
    else if(GPIO_Pin == MOTOR3_ALM_Pin)
    {
        return SENSOR_TYPE_MOTOR3_ALARM;
    }
    else if(GPIO_Pin == MOTOR1_RIGHT_LIMIT_Pin)
    {
        return SENSOR_TYPE_HOME_RIGHT_LIMIT;   // PE10 复用为 M1 归中右限位
    }
    else if(GPIO_Pin == SENSOR2_EXT_Pin)
    {
        return SENSOR_TYPE_EXT2;
    }
    else if(GPIO_Pin == SENSOR3_EXT_Pin)
    {
        return SENSOR_TYPE_EXT3;
    }
    else if(GPIO_Pin == SENSOR4_EXT_Pin)
    {
        return SENSOR_TYPE_EXT4;
    }
    else if(GPIO_Pin == SENSOR5_EXT_Pin)
    {
        return SENSOR_TYPE_EXT5;
    }
    else if(GPIO_Pin == SENSOR6_EXT_Pin)
    {
        return SENSOR_TYPE_EXT6;
    }
    else if(GPIO_Pin == SENSOR7_EXT_Pin)
    {
        return SENSOR_TYPE_EXT7;
    }
    
    return SENSOR_TYPE_UNKNOWN; // 默认返回未知传感器类型
}

/**
 * @brief  轮询门开到位传感器
 */
static void SensorDetect_PollDoorOpen(uint8_t door)
{
    bool current_state = (door == 1) ? (DOOR1_OPEN_READ() == GPIO_PIN_RESET)
                                     : (DOOR2_OPEN_READ() == GPIO_PIN_RESET);
    SensorType_t type = (door == 1) ? SENSOR_TYPE_DOOR1_OPEN : SENSOR_TYPE_DOOR2_OPEN;
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(type);
    if (!sensor) return;

    if (!SensorDetect_PollConfirm(sensor, current_state, HAL_GetTick())) return;

    sensor->last_event = current_state ? SENSOR_EVENT_OPEN : SENSOR_EVENT_CLOSE;
    SensorDetect_HandleDoorOpen(door, current_state);
}

/**
 * @brief  轮询门夹紧传感器
 */
static void SensorDetect_PollDoorClamp(uint8_t door)
{
    bool current_state = (door == 1) ? DOOR1_CLAMP_READ() : DOOR2_CLAMP_READ();
    SensorType_t type = (door == 1) ? SENSOR_TYPE_DOOR1_CLAMP : SENSOR_TYPE_DOOR2_CLAMP;
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(type);
    if (!sensor) return;

    if (!SensorDetect_PollConfirm(sensor, current_state, HAL_GetTick())) return;

    sensor->last_event = current_state ? SENSOR_EVENT_CLAMP : SENSOR_EVENT_RELEASE;
    SensorDetect_HandleDoorClamp(door, current_state);
}

/**
 * @brief  轮询原点/归中左限位传感器
 */
static void SensorDetect_PollHomeLeft(void)
{
    bool current_state = (Z_HOME_READ() == GPIO_PIN_RESET);
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(SENSOR_TYPE_HOME_LIMIT);
    if (!sensor) return;

    if (!SensorDetect_PollConfirm(sensor, current_state, HAL_GetTick())) return;

    sensor->last_event = current_state ? SENSOR_EVENT_HOME_FOUND : SENSOR_EVENT_NONE;
}

/**
 * @brief  轮询电机报警传感器
 */
static void SensorDetect_PollMotorAlarm(uint8_t motor)
{
    bool current_state = (motor == 1) ? MOTOR1_ALARM_READ()
                       : (motor == 2) ? MOTOR2_ALARM_READ() : MOTOR3_ALARM_READ();
    SensorType_t type = (motor == 1) ? SENSOR_TYPE_MOTOR1_ALARM
                      : (motor == 2) ? SENSOR_TYPE_MOTOR2_ALARM : SENSOR_TYPE_MOTOR3_ALARM;
    SensorStatus_t* sensor = SensorDetect_GetSensorStatus(type);
    if (!sensor) return;

    if (!SensorDetect_PollConfirm(sensor, current_state, HAL_GetTick())) return;

    sensor->last_event = current_state ? SENSOR_EVENT_ALARM : SENSOR_EVENT_NONE;
    if (current_state) {
        SensorDetect_HandleALARM(motor, HAL_GetTick());
        char sensor_name[16];
        snprintf(sensor_name, sizeof(sensor_name), "MOTOR%d", motor);
        Log_SensorEvent(sensor_name, "ALARM_TRIGGERED", true, "Polled motor alarm active");
    } else {
        // 报警释放：清除锁存标志，使系统可在报警消失后自动恢复
        // （原实现只打印不清除，导致 alarmStatus.motorX_alarm 置位后永远为 true，无法恢复）
        if (motor == 1) alarmStatus.motor1_alarm = false;
        else if (motor == 2) alarmStatus.motor2_alarm = false;
        else if (motor == 3) alarmStatus.motor3_alarm = false;
        char sensor_name[16];
        snprintf(sensor_name, sizeof(sensor_name), "MOTOR%d", motor);
        Log_SensorEvent(sensor_name, "ALARM_CLEARED", false, "Polled motor alarm released");
    }
}

/**
 * @brief  轮询所有传感器（全部传感器采用轮询，仅急停使用中断）
 * @note   在主循环或 10ms 定时任务中调用
 */
void SensorDetect_PollSensors(void)
{
    static uint32_t last_poll_time = 0;
    uint32_t current_tick = HAL_GetTick();

    if (current_tick - last_poll_time < 5) return;
    last_poll_time = current_tick;

    // ===== 门开/夹紧 =====
    SensorDetect_PollDoorOpen(1);
    SensorDetect_PollDoorOpen(2);
    SensorDetect_PollDoorClamp(1);
    SensorDetect_PollDoorClamp(2);

    // ===== 归中左限位（PF11） =====
    SensorDetect_PollHomeLeft();

    // ===== 电机报警 =====
    SensorDetect_PollMotorAlarm(1);
    SensorDetect_PollMotorAlarm(2);
    SensorDetect_PollMotorAlarm(3);

    // ===== 轮询扩展传感器（含归中右限位 PC9） =====
    for (uint8_t i = 0; i < EXT_SENSORS_COUNT; i++) {
        bool current_state = HAL_GPIO_ReadPin(ext_sensors[i].port, ext_sensors[i].pin) == GPIO_PIN_RESET;
        SensorStatus_t* sensor = SensorDetect_GetSensorStatus(ext_sensors[i].type);
        if (!sensor) continue;
        if (SensorDetect_PollConfirm(sensor, current_state, current_tick)) {
            sensor->last_event = current_state ? SENSOR_EVENT_EXT_TRIGGER : SENSOR_EVENT_NONE;
        }
    }
}