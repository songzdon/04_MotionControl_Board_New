#ifndef __DRONE_DOOR_FSM_H
#define __DRONE_DOOR_FSM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* 状态机核心定义（状态/事件枚举、上下文、事件分发） */
#include "fsm_core.h"
/* 外部交互类型（CAN 报文 / 传感器事件） */
#include "can_comm.h"
#include "sensor_detect.h"

/* ====================== 硬件电机编号宏 ====================== */
#define AXIS_HOME_MOTOR         1U    // M1：归中丝杠电机
#define AXIS_DOOR_LEFT_MOTOR    2U    // M2：左舱门电机
#define AXIS_DOOR_RIGHT_MOTOR   3U    // M3：右舱门电机

/* ====================== 运动行程参数宏(mm) ====================== */
#define DOOR_OPEN_POS_MM        10U
#define DOOR_CLOSE_POS_MM       0U

/* ====================== 运动控制参数宏 ====================== */
#define HOME_STAGE_WAIT_MS      1000U  // 归中两段动作间隔1s非阻塞延时
#define DOOR_MOVE_SPEED_MM_S    3000U
#define HOME_MOVE_SPEED_MM_S    3000U
#define DOOR_ACCEL_DEFAULT      1000U
#define HOME_ACCEL_DEFAULT      500U

/* ====================== 超时时间宏(ms) ====================== */
#define STATE_TIMEOUT_NORMAL    30000U
#define STATE_TIMEOUT_LONG      60000U
#define DOOR_MOVE_TIMEOUT       60000U
#define HOME_MOVE_TIMEOUT       60000U
#define FAULT_CLEAR_TIMEOUT     45000U

/* ====================== 调试参数限制宏 ====================== */
#define DEBUG_SPEED_MIN         10U
#define DEBUG_SPEED_MAX         500U
#define DEBUG_DISTANCE_MIN      1U
#define DEBUG_DISTANCE_MAX      1000U
#define DEBUG_ACCEL_MIN         50U
#define DEBUG_ACCEL_MAX         1000U

/* ====================== 故障代码定义（与CAN_FAULT映射对齐） ====================== */
#define FAULT_CODE_NONE             0x0000U
#define FAULT_CODE_COLLISION        CAN_FAULT_DOOR1
#define FAULT_CODE_MOTOR1_ALARM     CAN_FAULT_MOTOR1_ALARM
#define FAULT_CODE_MOTOR2_ALARM     CAN_FAULT_MOTOR2_ALARM
#define FAULT_CODE_MOTOR3_ALARM     CAN_FAULT_MOTOR3_ALARM
#define FAULT_CODE_Z_AXIS_LIMIT     CAN_FAULT_Z_HOME
#define FAULT_CODE_E_STOP           0x0010U
#define FAULT_CODE_TIMEOUT          0x0011U
#define FAULT_CODE_SENSOR_ERROR     0x0012U
#define FAULT_CODE_COMM_ERROR       0x0013U
#define FAULT_CODE_WATCHDOG_RESET   0x0014U // 程序跑飞看门狗故障
#define FAULT_CODE_MOTOR_ALARM      0x0015U // 电机报警触发故障
/* ====================== 状态机核心上下文 ====================== */
/* FSM_Context_t / SystemState_t / FsmEvent_t 等定义见 fsm_core.h */

/* ====================== 对外函数声明 ====================== */
/**
 * @brief 初始化状态机上下文、参数、标志位
 */
void DroneDoorFSM_Init(void);

/**
 * @brief 状态机主循环调度函数，10ms周期调用
 */
void DroneDoorFSM_Process(void);

/**
 * @brief 处理串口文本调试指令
 * @param cmd 字符串指令
 */
void DroneDoorFSM_HandleCommand(const char* cmd);

/**
 * @brief 解析CAN主控下发指令，执行流程切换
 * @param msg CAN接收报文指针
 */
void DroneDoorFSM_HandleCANMessage(CAN_Message_t* msg);

/**
 * @brief 限位/碰撞/电机报警传感器事件回调
 */
void DroneDoorFSM_HandleSensorEvent(SensorType_t sensor_type, SensorEvent_t event);

/**
 * @brief 急停硬件信号触发处理
 */
void DroneDoorFSM_HandleEmergencyStop(void);

/**
 * @brief 获取当前运行状态枚举
 */
SystemState_t DroneDoorFSM_GetCurrentState(void);

/**
 * @brief 状态枚举转可读字符串，用于串口打印/CAN上报
 */
const char* DroneDoorFSM_GetStateDescription(SystemState_t state);

/**
 * @brief 整机状态打包，串口打印调试信息
 */
void DroneDoorFSM_SendStatusReport(void);

/**
 * @brief 空闲态进入单电机调试模式
 */
void DroneDoorFSM_EnterDebugMode(uint8_t motor, uint16_t speed, uint32_t distance, uint16_t acceleration);

/**
 * @brief 退出调试模式，切回空闲
 */
void DroneDoorFSM_ExitDebugMode(void);

/**
 * @brief 清除故障标志、复位安全锁、返回空闲状态
 */
void DroneDoorFSM_ClearFault(void);

/**
 * @brief 设置用户运动参数（由UI Save调用）
 * @param center_dist_mm 归中行程 (mm)
 * @param open_speed_pps 开门速度 (PPS)
 * @param close_speed_pps 关门速度 (PPS)
 * @param accel_pps_s 加减速度 (PPS/s)
 * @param door_open_pos_mm 开门到位位置 (mm)
 * @param center_push_speed_pps 归中推出速度 (PPS)
 * @param home_search_speed_pps 归中回零速度 (PPS)
 */
void DroneDoorFSM_SetMotionParams(uint16_t center_dist_mm, uint16_t open_speed_pps,
                                   uint16_t close_speed_pps, uint16_t accel_pps_s,
                                   uint16_t door_open_pos_mm, uint16_t center_push_speed_pps,
                                   uint16_t home_search_speed_pps);

/**
 * @brief 读取用户运动参数（用于UI初始化或EEPROM加载）
 * @param center_dist_mm 输出-归中行程
 * @param open_speed_pps 输出-开门速度
 * @param close_speed_pps 输出-关门速度
 * @param accel_pps_s 输出-加减速度
 * @param door_open_pos_mm 输出-开门到位位置
 * @param center_push_speed_pps 输出-归中推出速度
 * @param home_search_speed_pps 输出-归中回零速度
 */
void DroneDoorFSM_GetMotionParams(uint16_t *center_dist_mm, uint16_t *open_speed_pps,
                                   uint16_t *close_speed_pps, uint16_t *accel_pps_s,
                                   uint16_t *door_open_pos_mm, uint16_t *center_push_speed_pps,
                                   uint16_t *home_search_speed_pps);

/**
 * @brief 设置归中推出方向（0=反向推出, 1=正向推出），立即生效并持久化到EEPROM由UI Save调用
 */
void DroneDoorFSM_SetCenterDirection(uint8_t direction);

/**
 * @brief 读取归中推出方向（0=反向推出, 1=正向推出）
 */
uint8_t DroneDoorFSM_GetCenterDirection(void);

/**
 * @brief 设置各轴最大速度限制（UI Save 调用，立即生效）
 */
void DroneDoorFSM_SetAxisMaxSpeeds(uint16_t m1_pps, uint16_t m2_pps, uint16_t m3_pps);

/**
 * @brief 读取各轴最大速度限制（用于UI初始化回填）
 */
void DroneDoorFSM_GetAxisMaxSpeeds(uint16_t *m1_pps, uint16_t *m2_pps, uint16_t *m3_pps);

/**
 * @brief 获取错误代码
 * @retval 错误码
 */
uint16_t DroneDoorFSM_GetFaultCode(void);

/**
 * @brief 获取急停状态
 */
bool DroneDoorFSM_CheckEmergencyStop(void);

/**
 * @brief 系统全局急停：切断脉冲+算法急停+触发舱门故障状态
 */
void EmergencyStopAllMotors(void);

/**
 * @brief  执行急停动作（停止脉冲，保持使能）
 * @retval None
 */
void EmergencyStop_Activate(void);

/**
 * @brief  急停释放后的自动恢复
 * @retval None
 */
void EmergencyStop_Release(void);
#ifdef __cplusplus
}
#endif

#endif /* __DRONE_DOOR_FSM_H */