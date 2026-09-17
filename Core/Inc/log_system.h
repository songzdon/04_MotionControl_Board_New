/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    log_system.h
  * @brief   统一日志系统 - 支持多级别日志和状态机事件追踪
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __LOG_SYSTEM_H__
#define __LOG_SYSTEM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* ====================== 日志级别定义 ====================== */
typedef enum {
    LOG_LEVEL_NONE = 0,      // 关闭所有日志
    LOG_LEVEL_ERROR,         // [ERR] 错误信息
    LOG_LEVEL_WARNING,       // [WRN] 警告信息
    LOG_LEVEL_INFO,          // [INFO] 一般信息
    LOG_LEVEL_DEBUG,         // [DBG] 调试信息
    LOG_LEVEL_VERBOSE        // [VRB] 详细信息（最详细）
} LogLevel_t;

/* ====================== 日志模块定义 ====================== */
typedef enum {
    LOG_MODULE_NONE = 0,     // 无模块
    LOG_MODULE_INIT,         // [INI] 初始化相关
    LOG_MODULE_FSM,          // [FSM] 状态机相关
    LOG_MODULE_SENSOR,       // [SEN] 传感器相关
    LOG_MODULE_MOTOR,        // [MOT] 电机相关
    LOG_MODULE_CAN,          // [CAN] 通信相关
    LOG_MODULE_UI,           // [UI] 界面相关
    LOG_MODULE_SYSTEM,       // [SYS] 系统相关
    LOG_MODULE_CMD,          // [CMD] 命令相关
    LOG_MODULE_ALL = 0xFF    // 所有模块
} LogModule_t;

/* ====================== 日志接口定义 ====================== */

/**
 * @brief 初始化日志系统
 */
void Log_Init(void);

/**
 * @brief 设置全局日志级别
 * @param level: 日志级别
 */
void Log_SetLevel(LogLevel_t level);

/**
 * @brief 获取当前日志级别
 * @retval 当前日志级别
 */
LogLevel_t Log_GetLevel(void);

/**
 * @brief 设置模块使能状态
 * @param module: 模块类型
 * @param enabled: true使能，false禁用
 */
void Log_SetModuleEnable(LogModule_t module, bool enabled);

/**
 * @brief 检查模块是否使能
 * @param module: 模块类型
 * @retval true使能，false禁用
 */
bool Log_IsModuleEnabled(LogModule_t module);

/**
 * @brief 通用日志输出函数
 * @param level: 日志级别
 * @param module: 模块类型
 * @param format: 格式化字符串
 * @param ...: 可变参数
 */
void Log_Output(LogLevel_t level, LogModule_t module, const char* format, ...);

/**
 * @brief 日志镜像钩子（弱函数）：由 web_serial 模块提供强实现，
 *        将每条日志转发到 USART2 供网页上位机显示。日志系统在输出时调用。
 * @param line 完整日志行（含级别/模块/时间戳，以 \r\n 结尾）
 */
void Log_WebMirror(const char* line);

/**
 * @brief 状态机状态切换日志
 * @param old_state: 旧状态
 * @param new_state: 新状态
 * @param reason: 切换原因
 * @param extra_info: 额外信息（可为NULL）
 */
void Log_FSM_StateChange(const char* old_state, const char* new_state, 
                         const char* reason, const char* extra_info);

/**
 * @brief 状态机事件日志
 * @param state: 当前状态
 * @param event: 事件描述
 * @param detail: 事件详情
 */
void Log_FSM_Event(const char* state, const char* event, const char* detail);

/**
 * @brief 传感器事件日志
 * @param sensor_type: 传感器类型
 * @param event: 事件类型
 * @param value: 触发值/状态
 * @param reason: 触发原因
 */
void Log_SensorEvent(const char* sensor_type, const char* event, 
                     bool value, const char* reason);

/**
 * @brief 故障触发日志
 * @param fault_code: 故障代码
 * @param reason: 触发原因
 * @param detail: 详细信息
 */
void Log_FaultTrigger(uint16_t fault_code, const char* reason, const char* detail);

/**
 * @brief 运动启动日志
 * @param axis: 运动轴
 * @param direction: 运动方向
 * @param speed: 速度
 * @param target: 目标位置
 */
void Log_MotionStart(uint8_t axis, const char* direction, uint32_t speed, int64_t target);

/**
 * @brief 运动完成日志
 * @param axis: 运动轴
 * @param reason: 完成原因
 * @param final_pos: 最终位置
 */
void Log_MotionComplete(uint8_t axis, const char* reason, int64_t final_pos);

/**
 * @brief 运动中断日志
 * @param axis: 运动轴
 * @param reason: 中断原因
 * @param current_pos: 当前位置
 */
void Log_MotionInterrupt(uint8_t axis, const char* reason, int64_t current_pos);

/**
 * @brief 级别转字符串
 * @param level: 日志级别
 * @retval 级别字符串（"NONE"/"ERR"/"WRN"/"INFO"/"DBG"/"VRB"），无效返回 "?"
 */
const char* Log_LevelToString(LogLevel_t level);

/**
 * @brief 模块转字符串
 * @param module: 模块类型
 * @retval 模块字符串（"INI"/"FSM"/"SEN"/"MOT"/"CAN"/"UI"/"SYS"/"CMD"），无效返回 "?"
 */
const char* Log_ModuleToString(LogModule_t module);

/**
 * @brief 字符串转级别（支持 "none"/"err"/"wrn"/"info"/"dbg"/"vrb" 及数字 "0"~"5"）
 * @param str: 字符串
 * @retval 解析成功的级别；解析失败返回 (LogLevel_t)-1
 */
LogLevel_t Log_StringToLevel(const char* str);

/**
 * @brief 字符串转模块（支持 "ini"/"fsm"/"sen"/"mot"/"can"/"ui"/"sys"/"cmd" 及 "all"）
 * @param str: 字符串
 * @retval 解析成功的模块；解析失败返回 (LogModule_t)-1
 */
LogModule_t Log_StringToModule(const char* str);

/* ====================== 便捷宏定义 ====================== */

// 根据模块和级别打印日志
#define LOG_PRINT(level, module, ...) \
    do { \
        if (level <= Log_GetLevel() && Log_IsModuleEnabled(module)) { \
            Log_Output(level, module, __VA_ARGS__); \
        } \
    } while(0)

// 各级别便捷宏
#define LOG_ERROR(module, ...)   LOG_PRINT(LOG_LEVEL_ERROR, module, __VA_ARGS__)
#define LOG_WARNING(module, ...) LOG_PRINT(LOG_LEVEL_WARNING, module, __VA_ARGS__)
#define LOG_INFO(module, ...)    LOG_PRINT(LOG_LEVEL_INFO, module, __VA_ARGS__)
#define LOG_DEBUG(module, ...)   LOG_PRINT(LOG_LEVEL_DEBUG, module, __VA_ARGS__)
#define LOG_VERBOSE(module, ...) LOG_PRINT(LOG_LEVEL_VERBOSE, module, __VA_ARGS__)

// 模块特定便捷宏
#define LOG_INI(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_INIT, __VA_ARGS__)
#define LOG_FSM(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_FSM, __VA_ARGS__)
#define LOG_SEN(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_SENSOR, __VA_ARGS__)
#define LOG_MOT(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_MOTOR, __VA_ARGS__)
#define LOG_CAN(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_CAN, __VA_ARGS__)
#define LOG_UI(...)     LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_UI, __VA_ARGS__)
#define LOG_SYS(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_SYSTEM, __VA_ARGS__)
#define LOG_CMD(...)    LOG_PRINT(LOG_LEVEL_INFO, LOG_MODULE_CMD, __VA_ARGS__)

// 调试级别模块宏
#define LOG_FSM_DBG(...) LOG_PRINT(LOG_LEVEL_DEBUG, LOG_MODULE_FSM, __VA_ARGS__)
#define LOG_SEN_DBG(...) LOG_PRINT(LOG_LEVEL_DEBUG, LOG_MODULE_SENSOR, __VA_ARGS__)
#define LOG_MOT_DBG(...) LOG_PRINT(LOG_LEVEL_DEBUG, LOG_MODULE_MOTOR, __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* __LOG_SYSTEM_H__ */