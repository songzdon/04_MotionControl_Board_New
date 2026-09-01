/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    log_system.c
  * @brief   统一日志系统实现
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "log_system.h"
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* 日志镜像弱钩子（默认空实现，web_serial.c 提供强实现转发到 USART2） */
__attribute__((weak)) void Log_WebMirror(const char* line) { (void)line; }

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

// 当前日志级别
static LogLevel_t current_log_level = LOG_LEVEL_DEBUG;

// 模块使能状态（默认所有模块使能）
static bool module_enabled[16] = {
    true,  // LOG_MODULE_NONE
    true,  // LOG_MODULE_INIT
    true,  // LOG_MODULE_FSM
    true,  // LOG_MODULE_SENSOR
    true,  // LOG_MODULE_MOTOR
    true,  // LOG_MODULE_CAN
    true,  // LOG_MODULE_UI
    true,  // LOG_MODULE_SYSTEM
    true,  // LOG_MODULE_CMD
    true,  // LOG_MODULE_ALL
    true,  // 保留
    true,  // 保留
    true,  // 保留
    true,  // 保留
    true,  // 保留
    true   // 保留
};

// 日志级别字符串
static const char* level_strings[] = {
    "NONE",  // LOG_LEVEL_NONE
    "ERR",   // LOG_LEVEL_ERROR
    "WRN",   // LOG_LEVEL_WARNING
    "INFO",  // LOG_LEVEL_INFO
    "DBG",   // LOG_LEVEL_DEBUG
    "VRB"    // LOG_LEVEL_VERBOSE
};

// 模块字符串
static const char* module_strings[] = {
    "NONE",  // LOG_MODULE_NONE
    "INI",   // LOG_MODULE_INIT
    "FSM",   // LOG_MODULE_FSM
    "SEN",   // LOG_MODULE_SENSOR
    "MOT",   // LOG_MODULE_MOTOR
    "CAN",   // LOG_MODULE_CAN
    "UI",    // LOG_MODULE_UI
    "SYS",   // LOG_MODULE_SYSTEM
    "CMD"    // LOG_MODULE_CMD
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Exported functions implementation ------------------------------------------*/

/**
 * @brief 初始化日志系统
 */
void Log_Init(void)
{
    // 默认日志级别为DEBUG，所有模块使能
    current_log_level = LOG_LEVEL_DEBUG;
    for (int i = 0; i < 16; i++) {
        module_enabled[i] = true;
    }
    printf("[INI] Log System Initialized, Level: DEBUG\r\n");
}

/**
 * @brief 设置全局日志级别
 * @param level: 日志级别
 */
void Log_SetLevel(LogLevel_t level)
{
    if (level >= LOG_LEVEL_NONE && level <= LOG_LEVEL_VERBOSE) {
        current_log_level = level;
        printf("[INI] Log Level set to: %s\r\n", level_strings[level]);
    }
}

/**
 * @brief 获取当前日志级别
 * @retval 当前日志级别
 */
LogLevel_t Log_GetLevel(void)
{
    return current_log_level;
}

/**
 * @brief 设置模块使能状态
 * @param module: 模块类型
 * @param enabled: true使能，false禁用
 */
void Log_SetModuleEnable(LogModule_t module, bool enabled)
{
    if (module >= LOG_MODULE_NONE && module < 16) {
        module_enabled[module] = enabled;
    }
}

/**
 * @brief 检查模块是否使能
 * @param module: 模块类型
 * @retval true使能，false禁用
 */
bool Log_IsModuleEnabled(LogModule_t module)
{
    if (module == LOG_MODULE_ALL) {
        return true;
    }
    if (module >= LOG_MODULE_NONE && module < 16) {
        return module_enabled[module];
    }
    return false;
}

/**
 * @brief 通用日志输出函数
 * @param level: 日志级别
 * @param module: 模块类型
 * @param format: 格式化字符串
 * @param ...: 可变参数
 */
void Log_Output(LogLevel_t level, LogModule_t module, const char* format, ...)
{
    char buffer[256];
    va_list args;
    
    // 获取时间戳（系统运行时间ms）
    uint32_t tick = HAL_GetTick();
    uint32_t seconds = tick / 1000;
    uint32_t ms = tick % 1000;
    
    // 构建日志头
    int header_len = snprintf(buffer, sizeof(buffer), "[%s][%s][%03u.%03u] ", 
                             level_strings[level], 
                             module_strings[module > 8 ? 0 : module],
                             (unsigned int)seconds, (unsigned int)ms);
    
    // 格式化消息内容
    va_start(args, format);
    vsnprintf(buffer + header_len, sizeof(buffer) - header_len, format, args);
    va_end(args);
    
    // 确保以\r\n结尾
    size_t len = strlen(buffer);
    if (len + 2 < sizeof(buffer)) {
        buffer[len] = '\r';
        buffer[len + 1] = '\n';
        buffer[len + 2] = '\0';
    }
    
    // 输出到串口
    printf("%s", buffer);

    // 镜像到网页上位机（USART2，弱钩子由 web_serial 实现）
    Log_WebMirror(buffer);
}

/**
 * @brief 状态机状态切换日志
 * @param old_state: 旧状态
 * @param new_state: 新状态
 * @param reason: 切换原因
 * @param extra_info: 额外信息（可为NULL）
 */
void Log_FSM_StateChange(const char* old_state, const char* new_state, 
                         const char* reason, const char* extra_info)
{
    if (extra_info) {
        Log_Output(LOG_LEVEL_INFO, LOG_MODULE_FSM, 
                  "State: %s -> %s, Reason: %s, Info: %s", 
                  old_state, new_state, reason, extra_info);
    } else {
        Log_Output(LOG_LEVEL_INFO, LOG_MODULE_FSM, 
                  "State: %s -> %s, Reason: %s", 
                  old_state, new_state, reason);
    }
}

/**
 * @brief 状态机事件日志
 * @param state: 当前状态
 * @param event: 事件描述
 * @param detail: 事件详情
 */
void Log_FSM_Event(const char* state, const char* event, const char* detail)
{
    if (detail) {
        Log_Output(LOG_LEVEL_DEBUG, LOG_MODULE_FSM, 
                  "State: %s, Event: %s, Detail: %s", 
                  state, event, detail);
    } else {
        Log_Output(LOG_LEVEL_DEBUG, LOG_MODULE_FSM, 
                  "State: %s, Event: %s", 
                  state, event);
    }
}

/**
 * @brief 传感器事件日志
 * @param sensor_type: 传感器类型
 * @param event: 事件类型
 * @param value: 触发值/状态
 * @param reason: 触发原因
 */
void Log_SensorEvent(const char* sensor_type, const char* event, 
                     bool value, const char* reason)
{
    Log_Output(LOG_LEVEL_INFO, LOG_MODULE_SENSOR, 
              "Sensor: %s, Event: %s, State: %s, Reason: %s", 
              sensor_type, event, value ? "TRIGGERED" : "RELEASED", reason);
}

/**
 * @brief 故障触发日志
 * @param fault_code: 故障代码
 * @param reason: 触发原因
 * @param detail: 详细信息
 */
void Log_FaultTrigger(uint16_t fault_code, const char* reason, const char* detail)
{
    Log_Output(LOG_LEVEL_ERROR, LOG_MODULE_FSM, 
              "Fault Triggered! Code: 0x%04X, Reason: %s, Detail: %s", 
              fault_code, reason, detail ? detail : "N/A");
}

/**
 * @brief 运动启动日志
 * @param axis: 运动轴
 * @param direction: 运动方向
 * @param speed: 速度
 * @param target: 目标位置
 */
void Log_MotionStart(uint8_t axis, const char* direction, uint32_t speed, int64_t target)
{
    Log_Output(LOG_LEVEL_INFO, LOG_MODULE_MOTOR, 
              "M%d Motion Start: Direction=%s, Speed=%d PPS, Target=%ld pulse", 
              axis, direction, speed, (long)target);
}

/**
 * @brief 运动完成日志
 * @param axis: 运动轴
 * @param reason: 完成原因
 * @param final_pos: 最终位置
 */
void Log_MotionComplete(uint8_t axis, const char* reason, int64_t final_pos)
{
    Log_Output(LOG_LEVEL_INFO, LOG_MODULE_MOTOR, 
              "M%d Motion Complete: Reason=%s, Final=%ld pulse", 
              axis, reason, (long)final_pos);
}

/**
 * @brief 运动中断日志
 * @param axis: 运动轴
 * @param reason: 中断原因
 * @param current_pos: 当前位置
 */
void Log_MotionInterrupt(uint8_t axis, const char* reason, int64_t current_pos)
{
    Log_Output(LOG_LEVEL_WARNING, LOG_MODULE_MOTOR, 
              "M%d Motion Interrupted: Reason=%s, Current=%ld pulse", 
              axis, reason, (long)current_pos);
}

/**
 * @brief 级别转字符串
 */
const char* Log_LevelToString(LogLevel_t level)
{
    if (level >= LOG_LEVEL_NONE && level <= LOG_LEVEL_VERBOSE) {
        return level_strings[level];
    }
    return "?";
}

/**
 * @brief 模块转字符串
 */
const char* Log_ModuleToString(LogModule_t module)
{
    switch (module) {
        case LOG_MODULE_INIT:   return "INI";
        case LOG_MODULE_FSM:    return "FSM";
        case LOG_MODULE_SENSOR: return "SEN";
        case LOG_MODULE_MOTOR:  return "MOT";
        case LOG_MODULE_CAN:    return "CAN";
        case LOG_MODULE_UI:     return "UI";
        case LOG_MODULE_SYSTEM: return "SYS";
        case LOG_MODULE_CMD:    return "CMD";
        case LOG_MODULE_ALL:    return "ALL";
        default:                return "?";
    }
}

/**
 * @brief 字符串转级别
 */
LogLevel_t Log_StringToLevel(const char* str)
{
    if (!str || str[0] == '\0') return (LogLevel_t)-1;
    // 数字形式 "0"~"5"
    if (str[1] == '\0' && str[0] >= '0' && str[0] <= '5') {
        return (LogLevel_t)(str[0] - '0');
    }
    if (strcmp(str, "none") == 0)  return LOG_LEVEL_NONE;
    if (strcmp(str, "err") == 0)   return LOG_LEVEL_ERROR;
    if (strcmp(str, "wrn") == 0 || strcmp(str, "warn") == 0) return LOG_LEVEL_WARNING;
    if (strcmp(str, "info") == 0)  return LOG_LEVEL_INFO;
    if (strcmp(str, "dbg") == 0 || strcmp(str, "debug") == 0) return LOG_LEVEL_DEBUG;
    if (strcmp(str, "vrb") == 0 || strcmp(str, "verbose") == 0) return LOG_LEVEL_VERBOSE;
    return (LogLevel_t)-1;
}

/**
 * @brief 字符串转模块
 */
LogModule_t Log_StringToModule(const char* str)
{
    if (!str || str[0] == '\0') return (LogModule_t)-1;
    if (strcmp(str, "ini") == 0 || strcmp(str, "init") == 0) return LOG_MODULE_INIT;
    if (strcmp(str, "fsm") == 0) return LOG_MODULE_FSM;
    if (strcmp(str, "sen") == 0 || strcmp(str, "sensor") == 0) return LOG_MODULE_SENSOR;
    if (strcmp(str, "mot") == 0 || strcmp(str, "motor") == 0) return LOG_MODULE_MOTOR;
    if (strcmp(str, "can") == 0) return LOG_MODULE_CAN;
    if (strcmp(str, "ui") == 0) return LOG_MODULE_UI;
    if (strcmp(str, "sys") == 0 || strcmp(str, "system") == 0) return LOG_MODULE_SYSTEM;
    if (strcmp(str, "cmd") == 0) return LOG_MODULE_CMD;
    if (strcmp(str, "all") == 0) return LOG_MODULE_ALL;
    return (LogModule_t)-1;
}