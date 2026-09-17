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

/* ====================== 复位原因位定义 ====================== */
#define RST_REASON_NONE      0x00U
#define RST_REASON_IWDG      0x01U   /* 独立看门狗复位（程序跑飞） */
#define RST_REASON_WWDG      0x02U   /* 窗口看门狗复位 */
#define RST_REASON_POR       0x04U   /* 上电/掉电复位（正常断电上电） */
#define RST_REASON_PIN       0x08U   /* NRST 引脚复位 */
#define RST_REASON_SOFT      0x10U   /* 软件复位 */

/* 异常复位（非正常断电上电） */
#define RST_REASON_ABNORMAL  (RST_REASON_IWDG | RST_REASON_WWDG | RST_REASON_SOFT)

/**
 * @brief  读取并清除复位原因（应在系统初始化最早阶段调用一次）
 * @retval 复位原因位掩码，见 RST_REASON_* 定义
 */
uint32_t System_GetResetReason(void);

/**
 * @brief  上电安全恢复调度（DroneDoorFSM_Init 之后调用一次）
 * @note   - 异常复位（看门狗/软件）→ 进 FAULT，记录看门狗故障码
 *         - 正常上电 → 进 IDLE，标记手动回零提示（UI初始化后显示）
 */
void System_StartupRecovery(void);

/**
 * @brief  UI初始化完成后调用：若正常上电需要手动回零，输出提示
 * @note   无屏模式：仅记录日志（日志镜像到网页上位机）
 */
void System_CheckStartupPopup(void);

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
 * @brief 从FSM读取运动参数并同步到UI上下文（无屏后为空实现，保留兼容旧调用）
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

/**
 * @brief 按键后备处理（无屏模式）：屏幕移除后按键不再驱动页面，
 *        目前仅 KEY1 绑定「清故障」，其余动作待确认后在此补充
 */
void Key_FallbackHandler(uint8_t key_id, KeyEvent_t event);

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