#ifndef __SYSTEM_CONTROL_H
#define __SYSTEM_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "key.h"
#include "can_comm.h"
#include "motion_alg.h"
#include "drone_door_fsm.h"
#include "sensor_detect.h"
#include "motor_control.h"
#include "param_storage.h"

#define SYS_DEBUG_ENABLE  0

/* 调试打印开关宏，全局统一控制串口输出 */
#define SYS_LOG_ENABLE        1
#if SYS_LOG_ENABLE
#define SYS_LOG(...)    printf(__VA_ARGS__)
#else
#define SYS_LOG(...)
#endif

/****************************************************************************
 * 系统顶层调度接口（主循环周期调用）
 ***************************************************************************/
/**
 * @brief 整机所有模块初始化（存储/传感器/电机/CAN/运动/舱门状态机）
 */
void InitializeModularSystem(void);

/**
 * @brief 从FSM读取运动参数并同步到UI上下文（开机加载EEPROM后调用）
 */
void System_LoadUIParams(void);

/**
 * @brief 串口接收缓冲区轮询处理，解析完整命令行
 */
void ProcessSystemCommands(void);

/**
 * @brief 单条文本命令统一分发入口
 * @param cmd 原始命令字符串
 */
void ProcessSystemCommand(const char* cmd);

/**
 * @brief CAN报文接收循环解析，转发至对应业务模块
 */
void CAN_ProcessIncomingMessages(void);

/**
 * @brief 运动算法周期调度，10ms定时调用
 */
void ProcessMotionControl(void);

/**
 * @brief 系统故障统一处理入口
 */
void HandleSystemFaults(void);

/**
 * @brief 急停软件消抖处理（主循环周期调用，电平稳定后确认状态翻转）
 */
void EStop_Process(void);

/**
 * @brief 整机综合状态打包上报（串口+CAN）
 */
void SendSystemStatusReport(void);

/**
 * @brief 低频调试打印循环（防刷屏）
 */
void DebugPrintLoop(void);

/****************************************************************************
 * 串口命令分发处理函数
 ***************************************************************************/
void HandleMotorCommand(const char* cmd);
void HandleSensorCommand(const char* cmd);
void HandleCANCommand(const char* cmd);
void HandleMotionCommand(const char* cmd);
void HandleParameterCommand(const char* cmd);
void HandleKeyCommand(const char* cmd);
void HandleDroneDoorCommand(const char* cmd);

/****************************************************************************
 * 状态打印调试接口
 ***************************************************************************/
void PrintSystemStatus(void);
void PrintMotorStatus(void);
void PrintSensorStatus(void);
void PrintCANStatus(void);
void PrintMotionStatus(void);
void PrintParameterStatus(void);

/****************************************************************************
 * 中断与外部事件回调
 ***************************************************************************/
/**
 * @brief GPIO外部中断统一回调，转发传感器检测
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

/**
 * @brief 按键按下/长按/双击/释放事件回调
 */
void KEY_EventHandler(uint8_t key_id, KeyEvent_t event);

/****************************************************************************
 * 模块内部依赖函数声明（供本c内部调用，外部不建议直接调用）
 ***************************************************************************/
#ifdef __SYSTEM_CONTROL_C_INTERNAL
void CAN_Comm_PrintStatus(void);
void CAN_Test(void);
void USART_SendString(const char* str);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __SYSTEM_CONTROL_H */