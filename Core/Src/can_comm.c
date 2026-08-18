/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can_comm.c
  * @brief   CAN总线收发、协议解析、主从指令交互实现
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
#include "can_comm.h"
#include "can.h"
#include <string.h>
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */
typedef struct
{
    uint16_t cmd_code;
    const char* cmd_str;
} CanCmdMap_t;

static const CanCmdMap_t g_can_cmd_map[] =
{
    // 顶层命令
    {CAN_CMD_DRONE_OPEN,      "open"},
    {CAN_CMD_DRONE_CLOSE,     "close"},
    {CAN_CMD_DRONE_HOME,      "home"},
    {CAN_CMD_STOP,            "stop"},
    {CAN_CMD_CLEAR_FAULT,     "clear_fault"},
    {CAN_CMD_GET_STATUS,      "status"},
    // 内部命令（状态机流转）
    {CAN_CMD_HOME_COMPLETE_ACK, "home_ack"},
    {CAN_CMD_TAKEOFF_FINISH,    "takeoff_ack"},
    // 其他可能的命令（根据你的需要补充）
    {CAN_CMD_EMERGENCY_STOP,  "stop"},   // 与 stop 相同，但可区别
    {0xFFFF, NULL}
};
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* CAN通信角色 */
static CAN_Role_t can_role = CAN_ROLE_NONE;

/* CAN消息发送和接收缓冲区 */
static CAN_Message_t tx_message;
static CAN_Message_t rx_message;

/* CAN消息队列 */
#define CAN_QUEUE_SIZE 32
typedef struct {
    CAN_Message_t messages[CAN_QUEUE_SIZE];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
} CAN_MessageQueue_t;

static CAN_MessageQueue_t tx_queue = {0};
static CAN_MessageQueue_t rx_queue = {0};

/* CAN通信统计 */
static uint16_t can_tx_count = 0;
static uint16_t can_rx_count = 0;
static uint16_t can_error_count = 0;

/* 定时器相关变量 */
static uint32_t can_last_process_time = 0;
static uint32_t can_last_heartbeat_time = 0;
static uint32_t can_system_uptime = 0;

/* 用户代码段 - 私有变量 */
static bool can_initialized = false;
// static uint8_t pending_response[8] = {0};
// static uint8_t pending_response_length = 0;
// static uint8_t pending_response_used = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* 内部函数声明 */
static void CAN_Comm_ProcessTxQueue(void);
static void CAN_Comm_ProcessRxQueue(void);

/* USER CODE END PFP */

const char* CAN_CodeToStr(uint16_t code)
{
    for(uint16_t i = 0; g_can_cmd_map[i].cmd_str != NULL; i++)
    {
        if(g_can_cmd_map[i].cmd_code == code)
        {
            return g_can_cmd_map[i].cmd_str;
        }
    }
    return NULL;
}

/* Exported functions implementation ------------------------------------------*/
/**
 * @brief  初始化CAN通信系统
 * @param  role: 设备角色 (主/从)
 */
void CAN_Comm_Init(CAN_Role_t role)
{
    // 清零所有缓冲区和计数器
    memset(&tx_message, 0, sizeof(CAN_Message_t));
    memset(&rx_message, 0, sizeof(CAN_Message_t));
    memset(&tx_queue, 0, sizeof(CAN_MessageQueue_t));
    memset(&rx_queue, 0, sizeof(CAN_MessageQueue_t));
    
    // 重置统计计数器
    can_tx_count = 0;
    can_rx_count = 0;
    can_error_count = 0;
    
    // 设置设备角色
    can_role = role;
    
    // 初始化时间
    can_last_process_time = HAL_GetTick();
    can_last_heartbeat_time = HAL_GetTick();
    can_system_uptime = 0;
    
    can_initialized = true;
    
    printf("CAN Communication System Initialized as %s\r\n",
           (role == CAN_ROLE_MASTER) ? "MASTER" : "SLAVE");
}

/**
 * @brief  CAN通信主处理函数
 */
void CAN_Comm_Process(void)
{
    uint32_t current_time = HAL_GetTick();
    
    if(!can_initialized) return;
    
    // 更新系统运行时间
    can_system_uptime = current_time / 1000;
    
    // 处理发送队列
    CAN_Comm_ProcessTxQueue();
    
    // 处理接收队列
    CAN_Comm_ProcessRxQueue();
    
    // 发送心跳消息 (每1秒)
    if(current_time - can_last_heartbeat_time >= CAN_HEARTBEAT_PERIOD)
    {
        //CAN_Comm_SendHeartbeatInternal();
        can_last_heartbeat_time = current_time;
    }
    
    can_last_process_time = current_time;
}

/**
 * @brief  发送CAN消息
 * @param  message: CAN消息结构体指针
 * @retval 发送结果 (0=成功, 非0=错误码)
 */
uint8_t CAN_Comm_SendMessage(CAN_Message_t* message)
{
    if(message == NULL || !can_initialized) return CAN_COMM_ERROR_PARAM_INVALID;
    
    // 检查数据长度是否有效：data[] 前 2 字节存 ID/type，数据最多 CAN_DATA_LENGTH-2 字节，
    // 否则 memcpy 会越界写入 data[8]（原实现当 data_len=7/8 时越界 1~2 字节）
    if(message->data_len > (CAN_DATA_LENGTH - 2)) return CAN_COMM_ERROR_PARAM_INVALID;
    
    // 根据角色选择正确的发送方式
    uint8_t data[8];
    uint8_t len = message->data_len;
    
    // 根据消息类型处理消息ID
    if(message->type == CAN_MSG_TYPE_COMMAND && can_role == CAN_ROLE_MASTER)
    {
        // 主板发送命令使用固定的主板命令ID
        data[0] = (uint8_t)message->id;
        data[1] = (uint8_t)message->type;
        memcpy(&data[2], message->data, len);
        len += 2;
        
        if(CAN1_Send_Msg(data, len) == 0)
        {
            can_tx_count++;
            return CAN_COMM_ERROR_NONE;
        }
    }
    else if(message->type == CAN_MSG_TYPE_STATUS && can_role == CAN_ROLE_SLAVE)
    {
        // 从板发送状态使用固定的从板状态ID
        data[0] = (uint8_t)message->id;
        data[1] = (uint8_t)message->type;
        memcpy(&data[2], message->data, len);
        len += 2;
        
        if(CAN1_Send_Msg(data, len) == 0)
        {
            can_tx_count++;
            return CAN_COMM_ERROR_NONE;
        }
    }
    else
    {
        // 通用发送方式
        data[0] = (uint8_t)message->id;
        data[1] = (uint8_t)message->type;
        memcpy(&data[2], message->data, len);
        len += 2;
        
        if(CAN1_Send_Msg(data, len) == 0)
        {
            can_tx_count++;
            return CAN_COMM_ERROR_NONE;
        }
    }
    
    return CAN_COMM_ERROR_TX_TIMEOUT;
}

/**
 * @brief  接收CAN消息
 * @param  message: CAN消息结构体指针 (用于接收数据)
 * @retval 是否有新消息 (true=有, false=无)
 */
bool CAN_Comm_ReceiveMessage(CAN_Message_t* message)
{
    if(message == NULL || !can_initialized) return false;
    
    // 检查接收队列
    if(rx_queue.count > 0)
    {
        // 从队列取出一条消息
        *message = rx_queue.messages[rx_queue.tail];
        rx_queue.tail = (rx_queue.tail + 1) % CAN_QUEUE_SIZE;
        rx_queue.count--;
        
        return true;
    }
    
    return false;
}

/**
 * @brief  发送状态反馈
 * @param  status: 状态反馈结构体指针
 * @retval 发送结果
 */
uint8_t CAN_Comm_SendStatusFeedback(CAN_StatusFeedback_t* status)
{
    if(status == NULL) return CAN_COMM_ERROR_PARAM_INVALID;
    
    CAN_Message_t message;
    
    // 构建消息
    message.id = (can_role == CAN_ROLE_SLAVE) ? CAN_ID_SLAVE_STATUS : CAN_ID_SLAVE_STATUS;
    message.type = CAN_MSG_TYPE_STATUS;
    message.data[0] = status->axis;
    message.data[1] = status->status;
    message.data[2] = (uint8_t)(status->position >> 24);
    message.data[3] = (uint8_t)(status->position >> 16);
    message.data[4] = (uint8_t)(status->position >> 8);
    message.data[5] = (uint8_t)status->position;
    message.data[6] = (uint8_t)(status->speed >> 8);
    message.data[7] = (uint8_t)status->speed;
    message.data_len = 8;
    message.timestamp = HAL_GetTick();
    
    return CAN_Comm_SendMessage(&message);
}

/**
 * @brief  发送报警消息
 * @param  alarm: 报警消息结构体指针
 * @retval 发送结果
 */
uint8_t CAN_Comm_SendAlarmMessage(CAN_AlarmMessage_t* alarm)
{
    if(alarm == NULL) return CAN_COMM_ERROR_PARAM_INVALID;
    
    CAN_Message_t message;
    
    // 构建消息
    message.id = CAN_ID_SLAVE_ALARM;
    message.type = CAN_MSG_TYPE_ALARM;
    message.data[0] = alarm->axis;
    message.data[1] = alarm->alarm_code;
    message.data[2] = alarm->alarm_level;
    message.data[3] = (uint8_t)(alarm->timestamp >> 8);
    message.data[4] = (uint8_t)alarm->timestamp;
    message.data[5] = 0;
    message.data[6] = 0;
    message.data[7] = 0;
    message.data_len = 8;
    message.timestamp = HAL_GetTick();
    
    return CAN_Comm_SendMessage(&message);
}

/**
 * @brief  发送心跳消息
 * @param  heartbeat: 心跳消息结构体指针
 * @retval 发送结果
 */
uint8_t CAN_Comm_SendHeartbeat(CAN_Heartbeat_t* heartbeat)
{
    if(heartbeat == NULL) return CAN_COMM_ERROR_PARAM_INVALID;
    
    CAN_Message_t message;
    
    // 构建消息
    message.id = CAN_ID_HEARTBEAT;
    message.type = CAN_MSG_TYPE_HEARTBEAT;
    message.data[0] = heartbeat->role;
    message.data[1] = heartbeat->status;
    message.data[2] = (uint8_t)(heartbeat->uptime >> 8);
    message.data[3] = (uint8_t)heartbeat->uptime;
    message.data[4] = (uint8_t)(heartbeat->cpu_load >> 8);
    message.data[5] = (uint8_t)heartbeat->cpu_load;
    message.data[6] = 0;
    message.data[7] = 0;
    message.data_len = 8;
    message.timestamp = HAL_GetTick();
    
    return CAN_Comm_SendMessage(&message);
}

/**
 * @brief  处理接收到的CAN消息
 * @param  message: 接收到的CAN消息
 * @retval None
 */
void CAN_Comm_ProcessReceivedMessage(CAN_Message_t* message)
{
    if(message == NULL || !can_initialized) return;
    
    // 将消息添加到接收队列
    if(rx_queue.count < CAN_QUEUE_SIZE)
    {
        rx_queue.messages[rx_queue.head] = *message;
        rx_queue.head = (rx_queue.head + 1) % CAN_QUEUE_SIZE;
        rx_queue.count++;
        can_rx_count++;
        
        // 仅将消息放入队列，实际处理由上层模块负责
        (void)message;
    }
    else
    {
        // 队列满，增加错误计数
        can_error_count++;
        printf("CAN RX queue full, message dropped!\r\n");
    }
}

/**
 * @brief  启动CAN通讯模块
 * @retval None
 */
void CAN_Comm_Start(void)
{
    if(!can_initialized)
    {
        return;
    }

    MX_CAN1_Init();
    if(HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        printf("CAN start failed\r\n");
        return;
    }

    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    printf("CAN communication started\r\n");
}

/**
 * @brief  上报CAN故障
 * @param  fault_code: 故障代码
 * @retval None
 */
void CAN_Comm_ReportFault(uint8_t fault_code)
{
    CAN_AlarmMessage_t alarm = {0};
    alarm.axis = 0;
    alarm.alarm_code = fault_code;
    alarm.alarm_level = 2;
    alarm.timestamp = (uint16_t)(HAL_GetTick() & 0xFFFF);
    CAN_Comm_SendAlarmMessage(&alarm);
}

/**
 * @brief  上报门状态
 * @param  door: 门号
 * @param  state: 门状态
 * @retval None
 */
void CAN_Comm_ReportDoorSensor(uint8_t door, uint8_t state)
{
    CAN_StatusFeedback_t status = {0};
    status.axis = door;
    status.status = state;
    status.position = 0;
    status.speed = 0;
    status.alarm = 0;
    CAN_Comm_SendStatusFeedback(&status);
}

/**
 * @brief  上报Z轴原点限位状态
 * @param  triggered: 是否触发
 * @retval None
 */
void CAN_Comm_ReportZHomeLimit(bool triggered)
{
    CAN_StatusFeedback_t status = {0};
    status.axis = 3;
    status.status = triggered ? DOOR_SENSOR_OPEN : DOOR_SENSOR_CLOSED;
    status.position = 0;
    status.speed = 0;
    status.alarm = 0;
    CAN_Comm_SendStatusFeedback(&status);
}

/**
 * @brief  处理查询命令
 * @param  query: 查询数据
 * @retval 处理结果
 */
uint8_t CAN_Comm_ProcessQuery(uint8_t* query)
{
    if(query == NULL) return CAN_COMM_ERROR_PARAM_INVALID;
    
    printf("Received query: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
           query[0], query[1], query[2], query[3], query[4], query[5], query[6], query[7]);
    
    // TODO: 实现查询处理逻辑
    return CAN_COMM_ERROR_NONE;
}

/**
 * @brief  检查连接状态
 * @retval true: 已连接, false: 未连接
 */
bool CAN_Comm_IsConnected(void)
{
    // 简单的连接检查：如果发送过消息或接收到消息，认为已连接
    return (can_tx_count > 0 || can_rx_count > 0) && can_initialized;
}

/**
 * @brief  获取CAN错误计数
 * @retval 错误计数
 */
uint16_t CAN_Comm_GetErrorCount(void)
{
    return can_error_count;
}

/**
 * @brief  获取消息发送计数
 * @retval 发送计数
 */
uint16_t CAN_Comm_GetTxCount(void)
{
    return can_tx_count;
}

/**
 * @brief  获取消息接收计数
 * @retval 接收计数
 */
uint16_t CAN_Comm_GetRxCount(void)
{
    return can_rx_count;
}

/**
 * @brief  打印CAN通信状态
 */
void CAN_Comm_PrintStatus(void)
{
    printf("\n=== CAN Communication Status ===\r\n");
    printf("Role: %s\r\n", (can_role == CAN_ROLE_MASTER) ? "MASTER" : "SLAVE");
    printf("Initialized: %s\r\n", can_initialized ? "YES" : "NO");
    printf("Connected: %s\r\n", CAN_Comm_IsConnected() ? "YES" : "NO");
    printf("TX Count: %u\r\n", can_tx_count);
    printf("RX Count: %u\r\n", can_rx_count);
    printf("Error Count: %u\r\n", can_error_count);
    printf("System Uptime: %lu seconds\r\n", (unsigned long)can_system_uptime);
    printf("==============================\r\n");
}

/**
 * @brief  打印CAN消息统计
 */
void CAN_Comm_PrintStatistics(void)
{
    printf("\n=== CAN Message Statistics ===\r\n");
    printf("TX Queue: %d/%d\r\n", tx_queue.count, CAN_QUEUE_SIZE);
    printf("RX Queue: %d/%d\r\n", rx_queue.count, CAN_QUEUE_SIZE);
    printf("TX Rate: %.1f msg/s\r\n", (float)can_tx_count / (can_system_uptime ? (float)can_system_uptime : 1.0));
    printf("RX Rate: %.1f msg/s\r\n", (float)can_rx_count / (can_system_uptime ? (float)can_system_uptime : 1.0));
    printf("==============================\r\n");
}

/* Private functions implementation -----------------------------------------*/
/**
 * @brief  处理发送队列
 */
static void CAN_Comm_ProcessTxQueue(void)
{
    while(tx_queue.count > 0)
    {
        // 从队列取出一条消息发送
        CAN_Message_t* msg = &tx_queue.messages[tx_queue.tail];
        
        if(CAN_Comm_SendMessage(msg) == CAN_COMM_ERROR_NONE)
        {
            tx_queue.tail = (tx_queue.tail + 1) % CAN_QUEUE_SIZE;
            tx_queue.count--;
        }
        else
        {
            // 发送失败，保留在队列中，稍后重试
            break;
        }
    }
}

/**
 * @brief  处理接收队列
 */
static void CAN_Comm_ProcessRxQueue(void)
{
    uint8_t raw_data[8];
    uint8_t len = 0;
    CAN_Message_t message;

    while((len = CAN1_Receive_Msg(raw_data)) > 0)
    {
        if(len < 2)
        {
            can_error_count++;
            continue;
        }

        message.id = (CAN_MessageID_t)raw_data[0];
        message.type = (CAN_MsgType_t)raw_data[1];
        message.data_len = (len > 2) ? (len - 2) : 0;
        if(message.data_len > CAN_DATA_LENGTH)
        {
            message.data_len = CAN_DATA_LENGTH;
        }
        memset(message.data, 0, sizeof(message.data));
        if(message.data_len > 0)
        {
            memcpy(message.data, &raw_data[2], message.data_len);
        }
        message.timestamp = HAL_GetTick();

        CAN_Comm_ProcessReceivedMessage(&message);
    }
}
