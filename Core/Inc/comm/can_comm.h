/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can_comm.h
  * @brief   CAN总线收发、协议解析、主从指令交互、状态上传模块
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that be found in the LICENSE file
  * in the root directory of this software component.
  * If no software comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __CAN_COMM_H__
#define __CAN_COMM_H__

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

/* CAN消息ID定义 */
typedef enum {
    CAN_ID_MASTER_CMD      = 0x001,  // 主板控制命令
    CAN_ID_SLAVE_STATUS    = 0x002,  // 从板状态反馈
    CAN_ID_SLAVE_ALARM    = 0x003,  // 从板故障告警
    CAN_ID_SLAVE_RESPONSE = 0x004,  // 从板响应
    CAN_ID_HEARTBEAT       = 0x005,  // 心跳消息
    CAN_ID_MASTER_QUERY    = 0x006,  // 主板查询请求
    CAN_ID_SLAVE_DATA      = 0x007   // 从板数据传输
} CAN_MessageID_t;

/* CAN设备角色枚举 */
typedef enum {
    CAN_ROLE_MASTER = 0,    // 主板
    CAN_ROLE_SLAVE,         // 从板
    CAN_ROLE_NONE           // 未设置
} CAN_Role_t;

/* CAN消息类型枚举 */
typedef enum {
    CAN_MSG_TYPE_COMMAND = 0,   // 命令消息
    CAN_MSG_TYPE_STATUS,        // 状态消息
    CAN_MSG_TYPE_ALARM,        // 报警消息
    CAN_MSG_TYPE_RESPONSE,      // 响应消息
    CAN_MSG_TYPE_HEARTBEAT,    // 心跳消息
    CAN_MSG_TYPE_QUERY         // 查询消息
} CAN_MsgType_t;

/* CAN命令码枚举 */
typedef enum {
    CAN_CMD_MOVE_ABSOLUTE = 0,  // 绝对位置运动
    CAN_CMD_MOVE_RELATIVE,      // 相对位置运动
    CAN_CMD_SET_SPEED,          // 设置速度
    CAN_CMD_SET_ACCELERATION,   // 设置加速度
    CAN_CMD_SET_DIRECTION,       // 设置方向
    CAN_CMD_START,              // 启动运动
    CAN_CMD_STOP,               // 停止运动
    CAN_CMD_HOME_SEARCH,        // 回零搜索
    CAN_CMD_EMERGENCY_STOP,     // 紧急停止
    CAN_CMD_GET_STATUS,         // 获取状态
    CAN_CMD_RESET,              // 系统复位
    CAN_CMD_SET_PARAM,          // 设置参数
    CAN_CMD_GET_PARAM,          // 获取参数
    CAN_CMD_DRONE_OPEN,         // 打开舱门
    CAN_CMD_DRONE_HOME,         // 归中
    CAN_CMD_DRONE_CLOSE,        // 关闭舱门
    CAN_CMD_CLEAR_FAULT,        // 清除故障
    CAN_CMD_TAKEOFF_FINISH,     // 飞机出舱完成，关舱触发
    CAN_CMD_HOME_COMPLETE_ACK   // 上位确认归中完成，解锁关舱
} CAN_Command_t;

/* CAN错误码枚举 */
typedef enum {
    CAN_COMM_ERROR_NONE = 0,         // 无错误
    CAN_COMM_ERROR_TX_TIMEOUT,       // 发送超时
    CAN_COMM_ERROR_RX_OVERFLOW,      // 接收溢出
    CAN_COMM_ERROR_BUS_ERROR,        // 总线错误
    CAN_COMM_ERROR_PARAM_INVALID,    // 参数无效
    CAN_COMM_ERROR_COMMAND_FAILED    // 命令执行失败
} CAN_Error_t;

/* CAN故障码定义 */
#define CAN_FAULT_NONE               0x00
#define CAN_FAULT_MOTOR1_ALARM       0x01
#define CAN_FAULT_MOTOR2_ALARM       0x02
#define CAN_FAULT_MOTOR3_ALARM       0x03
#define CAN_FAULT_DOOR1              0x10
#define CAN_FAULT_DOOR2              0x11
#define CAN_FAULT_Z_HOME             0x12

/* 门传感器定义 */
#define DOOR_1                       1
#define DOOR_2                       2

#define DOOR_SENSOR_CLAMPED          0
#define DOOR_SENSOR_RELEASED         1
#define DOOR_SENSOR_CLOSED           2
#define DOOR_SENSOR_OPEN             3

/* CAN运动指令结构体 */
typedef struct {
    uint8_t axis;               // 轴号 (1-3)
    uint8_t command;           // 命令码
    int32_t position;          // 位置参数 (脉冲数)
    uint16_t speed;             // 速度参数 (0-1000)
    uint16_t acceleration;      // 加速度参数
    uint8_t direction;         // 方向 (0=正向, 1=反向)
    uint8_t reserved[2];        // 保留字节
} CAN_MotionCommand_t;

/* CAN状态反馈结构体 */
typedef struct {
    uint8_t axis;               // 轴号 (1-3)
    uint8_t status;            // 电机状态
    uint32_t position;         // 当前位置
    uint16_t speed;            // 当前速度
    uint8_t alarm;             // 报警状态
    uint8_t reserved[3];        // 保留字节
} CAN_StatusFeedback_t;

/* CAN报警消息结构体 */
typedef struct {
    uint8_t axis;               // 轴号 (1-3)
    uint8_t alarm_code;        // 报警代码
    uint8_t alarm_level;       // 报警级别 (0=信息, 1=警告, 2=错误)
    uint16_t timestamp;        // 时间戳
    uint8_t reserved[3];        // 保留字节
} CAN_AlarmMessage_t;

/* CAN心跳消息结构体 */
typedef struct {
    uint8_t role;              // 设备角色
    uint8_t status;           // 运行状态
    uint16_t uptime;          // 运行时间(秒)
    uint16_t cpu_load;        // CPU负载百分比
    uint8_t reserved[2];       // 保留字节
} CAN_Heartbeat_t;

/* CAN消息通用结构体 */
typedef struct {
    CAN_MessageID_t id;        // 消息ID
    CAN_MsgType_t type;        // 消息类型
    uint8_t data[8];          // 数据内容
    uint8_t data_len;         // 数据长度
    uint32_t timestamp;       // 时间戳
} CAN_Message_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* CAN消息数据长度 */
#define CAN_DATA_LENGTH         8

/* CAN消息状态位 */
#define CAN_MSG_FLAG_ACK        0x01
#define CAN_MSG_FLAG_RESPONSE  0x02
#define CAN_MSG_FLAG_ERROR      0x04

/* CAN通信周期（毫秒） */
#define CAN_COMM_PERIOD        10
#define CAN_HEARTBEAT_PERIOD   1000

/* CAN超时时间（毫秒） */
#define CAN_TIMEOUT_TX          100
#define CAN_TIMEOUT_RESPONSE   1000

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* CAN消息创建宏 */
#define CAN_CREATE_CMD(axis, cmd, data) \
    {CAN_ID_MASTER_CMD, CAN_MSG_TYPE_COMMAND, {axis, cmd, 0, 0, 0, 0, 0, 0}, 2}

#define CAN_CREATE_STATUS(axis, status, pos, speed, alarm) \
    {CAN_ID_SLAVE_STATUS, CAN_MSG_TYPE_STATUS, {axis, status, (uint8_t)(pos>>24), (uint8_t)(pos>>16), (uint8_t)(pos>>8), (uint8_t)pos, (uint8_t)(speed>>8), (uint8)speed}, 8}

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */
const char* CAN_CodeToStr(uint16_t code);

/**
 * @brief  初始化CAN通信系统
 * @param  role: 设备角色 (主/从)
 * @retval None
 */
void CAN_Comm_Init(CAN_Role_t role);

/**
 * @brief  CAN通信主处理函数（应在主循环中调用）
 * @retval None
 */
void CAN_Comm_Process(void);

/**
 * @brief  发送CAN消息
 * @param  message: CAN消息结构体指针
 * @retval 发送结果 (0=成功, 非0=错误码)
 */
uint8_t CAN_Comm_SendMessage(CAN_Message_t* message);

/**
 * @brief  接收CAN消息
 * @param  message: CAN消息结构体指针 (用于接收数据)
 * @retval 是否有新消息 (true=有, false=无)
 */
bool CAN_Comm_ReceiveMessage(CAN_Message_t* message);

/**
 * @brief  发送状态反馈
 * @param  status: 状态反馈结构体指针
 * @retval 发送结果
 */
uint8_t CAN_Comm_SendStatusFeedback(CAN_StatusFeedback_t* status);

/**
 * @brief  发送报警消息
 * @param  alarm: 报警消息结构体指针
 * @retval 发送结果
 */
uint8_t CAN_Comm_SendAlarmMessage(CAN_AlarmMessage_t* alarm);

/**
 * @brief  发送心跳消息
 * @param  heartbeat: 心跳消息结构体指针
 * @retval 发送结果
 */
uint8_t CAN_Comm_SendHeartbeat(CAN_Heartbeat_t* heartbeat);

/**
 * @brief  处理接收到的CAN消息
 * @param  message: 接收到的CAN消息
 * @retval None
 */
void CAN_Comm_ProcessReceivedMessage(CAN_Message_t* message);

/**
 * @brief  处理运动控制命令
 * @param  command: 运动命令
 * @retval 处理结果
 */
uint8_t c(CAN_MotionCommand_t* command);

/**
 * @brief  启动CAN通信
 * @retval None
 */
void CAN_Comm_Start(void);

/**
 * @brief  上报故障码
 * @param  fault_code: 故障代码
 * @retval None
 */
void CAN_Comm_ReportFault(uint8_t fault_code);

/**
 * @brief  上报门传感器状态
 * @param  door: 门号
 * @param  state: 门状态
 * @retval None
 */
void CAN_Comm_ReportDoorSensor(uint8_t door, uint8_t state);

/**
 * @brief  上报Z轴原点限位状态
 * @param  triggered: 是否触发
 * @retval None
 */
void CAN_Comm_ReportZHomeLimit(bool triggered);

/**
 * @brief  处理查询命令
 * @param  query: 查询数据
 * @retval 处理结果
 */
uint8_t CAN_Comm_ProcessQuery(uint8_t* query);

/**
 * @brief  检查连接状态
 * @retval true: 已连接, false: 未连接
 */
bool CAN_Comm_IsConnected(void);

/**
 * @brief  获取CAN错误计数
 * @retval 错误计数
 */
uint16_t CAN_Comm_GetErrorCount(void);

/**
 * @brief  获取消息发送计数
 * @retval 发送计数
 */
uint16_t CAN_Comm_GetTxCount(void);

/**
 * @brief  获取消息接收计数
 * @retval 接收计数
 */
uint16_t CAN_Comm_GetRxCount(void);

/**
 * @brief  打印CAN通信状态
 * @retval None
 */
void CAN_Comm_PrintStatus(void);

/**
 * @brief  打印CAN消息统计
 * @retval None
 */
void CAN_Comm_PrintStatistics(void);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_COMM_H__ */