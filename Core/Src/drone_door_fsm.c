/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    drone_door_fsm.c
  * @brief   无人机起降舱门控制系统状态机实现
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no software comes with this software, it is provided AS-IS.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "drone_door_fsm.h"
#include "system_control.h"
#include "motion_alg.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "key.h"
#include "param_storage.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

/* Private defines -----------------------------------------------------------*/
// 硬件电机 -> 算法轴号映射
#define HW_AXIS_TO_ALG(hw)    ((hw) - 1U)
#define ALG_AXIS_TO_HW(alg)   ((alg) + 1U)

/* ====================== 状态机通用宏 ====================== */
// 状态超时判断
#define FSM_TIMEOUT(current_ms, timeout_ms) ((current_ms - fsm_context.state_enter_time) > (timeout_ms))
// 状态切换统一入口
#define FSM_SET_STATE(new_state, reason) FSM_TransitionState((new_state), (reason))
// 毫米转脉冲：hw=硬件轴号1/2/3
#define MM_TO_PULSE(hw, mm_val)  Alg_MmToPulse((hw), (uint32_t)(mm_val))
// 脉冲转毫米：hw=硬件轴号1/2/3
#define PULSE_TO_MM(hw, pulse_val) Alg_PulseToMm((hw), (int64_t)(pulse_val))

/* Private variables ---------------------------------------------------------*/
static FSM_Context_t fsm_context = {0};
static bool fsm_initialized = false;

/* Private function prototypes -----------------------------------------------*/
static void FSM_StateIdle(void);
static void FSM_StateDoorOpen(void);
static void FSM_StateHomeReturn(void);
static void FSM_StateDoorClose(void);
static void FSM_StateFault(void);
static void FSM_StateDebug(void);

static void FSM_EnterIdle(void);
static void FSM_EnterDoorOpen(void);
static void FSM_EnterHomeReturn(void);
static void FSM_EnterDoorClose(void);
static void FSM_EnterFault(void);
static void FSM_EnterDebug(void);

static void FSM_ExitIdle(void);
static void FSM_ExitDoorOpen(void);
static void FSM_ExitHomeReturn(void);
static void FSM_ExitDoorClose(void);
static void FSM_ExitFault(void);
static void FSM_ExitDebug(void);

static bool FSM_CheckAllCollision(void);
static bool FSM_CheckMotorAlarms(void);
static bool FSM_CheckEmergencyStop(void);
static void FSM_StopAllMotors(void);
static void FSM_TransitionState(SystemState_t new_state, TransitionReason_t reason);
static void FSM_RefreshAxisPos(void);
static void FSM_TriggerFault(uint16_t fault_code);
static bool FSM_IsAxisMotionDone(uint8_t hw_axis);

/**
 * @brief 初始化状态机
 */
void DroneDoorFSM_Init(void)
{
    if (fsm_initialized) return;

    memset(&fsm_context, 0, sizeof(FSM_Context_t));
    fsm_context.current_state = SYS_STATE_IDLE;
    fsm_context.previous_state = SYS_STATE_IDLE;
    fsm_context.trans_reason = TRANS_REASON_NONE;
    fsm_context.state_enter_time = HAL_GetTick();
    fsm_context.wdg_tick = HAL_GetTick();

    fsm_context.home_mode = HOME_MODE_NORMAL;
    fsm_context.door_mode = DOOR_MODE_NORMAL;
    fsm_context.drone_status = DRONE_NONE;
    fsm_context.door_opened = false;
    fsm_context.fault_code = FAULT_CODE_NONE;
    fsm_context.fault_cleared = true;
    fsm_context.debug_speed = DOOR_MOVE_SPEED_MM_S;
    fsm_context.debug_distance = 100U;
    fsm_context.debug_acceleration = DOOR_ACCEL_DEFAULT;
    fsm_context.home_target_mm = 50;
    fsm_context.door_open_pos_mm = DOOR_OPEN_POS_MM;

    // 用户运动参数默认值
    fsm_context.user_door_open_speed_pps = DOOR_MOVE_SPEED_MM_S;
    fsm_context.user_door_close_speed_pps = DOOR_MOVE_SPEED_MM_S;
    fsm_context.user_door_accel_pps_s = DOOR_ACCEL_DEFAULT;
    fsm_context.center_push_speed_pps = 3000;
    fsm_context.home_search_speed_pps = 3000;

    // 尝试从 EEPROM 加载用户参数
    uint16_t eeprom_val;
    if (ParamStorage_Read(PARAM_ID_CENTER_DISTANCE, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.home_target_mm = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_DOOR_SPEED, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.user_door_open_speed_pps = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_DOOR_CLOSE_SPEED, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.user_door_close_speed_pps = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_ACCELERATION, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.user_door_accel_pps_s = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_DOOR_OPEN_POS, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.door_open_pos_mm = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_CENTER_PUSH_SPEED, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.center_push_speed_pps = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_HOME_SEARCH_SPEED, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.home_search_speed_pps = eeprom_val;
    if (ParamStorage_Read(PARAM_ID_CENTER_DIR, &eeprom_val, sizeof(eeprom_val)) == STORAGE_OK)
        fsm_context.center_direction = (uint8_t)(eeprom_val & 0x01);
    Alg_SetCenterSpeeds(fsm_context.home_search_speed_pps, fsm_context.center_push_speed_pps);
    Alg_SetCenterDirection(fsm_context.center_direction != 0);

    // 加载各轴系统参数（最大速度限制 / 默认方向）
    SystemParameters_t sys_p;
    if (ParamStorage_GetSystemParams(&sys_p) == STORAGE_OK)
    {
        for (uint8_t a = 0; a < 3; a++)
        {
            fsm_context.motor_max_speed[a] = (uint16_t)sys_p.motor_max_speeds[a];
            Alg_SetAxisMaxSpeed(a, sys_p.motor_max_speeds[a]);
            MC_SetDir(a + 1, sys_p.default_motor_directions[a] != 0);
        }
    }
    else
    {
        // EEPROM 无系统参数：使用默认限速 5000（与算法层默认一致）
        for (uint8_t a = 0; a < 3; a++)
        {
            fsm_context.motor_max_speed[a] = 5000;
            Alg_SetAxisMaxSpeed(a, 5000);
        }
    }

    fsm_initialized = true;
    printf("Drone Door FSM & Motion Alg Initialized\r\n");
}

/**
 * @brief 状态机主处理函数，10ms周期调用
 */
void DroneDoorFSM_Process(void)
{
    uint32_t now_tick = HAL_GetTick();
    fsm_context.wdg_tick = now_tick;

    // 实时刷新三轴硬件脉冲坐标
    FSM_RefreshAxisPos();

    // 全程刷新碰撞、电机报警状态（故障态也更新）
    bool motor_alarm = FSM_CheckMotorAlarms();
    bool collision = FSM_CheckAllCollision();

    // 全局急停检测
    if (FSM_CheckEmergencyStop())
    {
        if (fsm_context.current_state != SYS_STATE_FAULT)
        {
            FSM_TriggerFault(FAULT_CODE_E_STOP);
        }
        goto run_fsm;
    }

    // 非故障状态才主动触发电机故障
    if ((motor_alarm || collision) && fsm_context.current_state != SYS_STATE_FAULT)
    {
        FSM_TriggerFault(FAULT_CODE_MOTOR_ALARM);
        goto run_fsm;
    }

run_fsm:
    // 状态机主调度
    switch (fsm_context.current_state)
    {
        case SYS_STATE_IDLE:
            FSM_StateIdle();
            break;
        case SYS_STATE_DOOR_OPEN:
            FSM_StateDoorOpen();
            break;
        case SYS_STATE_HOME_RETURN:
            FSM_StateHomeReturn();
            break;
        case SYS_STATE_DOOR_CLOSE:
            FSM_StateDoorClose();
            break;
        case SYS_STATE_FAULT:
            FSM_StateFault();
            break;
        case SYS_STATE_DEBUG:
            FSM_StateDebug();
            break;
    }
}

/**
 * @brief 串口文本指令处理
 */
void DroneDoorFSM_HandleCommand(const char* cmd)
{
    if (!cmd || strlen(cmd) == 0) return;

    char cmd_copy[128];
    strncpy(cmd_copy, cmd, sizeof(cmd_copy) - 1);
    cmd_copy[sizeof(cmd_copy) - 1] = '\0';
    printf("FSM CMD: %s\r\n", cmd_copy);
    int len = strlen(cmd_copy);
    while (len > 0 && (cmd_copy[len-1] == '\r' || cmd_copy[len-1] == '\n'))
        cmd_copy[--len] = '\0';

    switch (fsm_context.current_state)
    {
        case SYS_STATE_IDLE:
            if (strcmp(cmd_copy, "open_land") == 0)
            {
                fsm_context.flow_type = FLOW_TYPE_LANDING;
                FSM_SET_STATE(SYS_STATE_DOOR_OPEN, TRANS_REASON_CMD);
            }
            else if (strcmp(cmd_copy, "open_takeoff") == 0)
            {
                fsm_context.flow_type = FLOW_TYPE_TAKEOFF;
                FSM_SET_STATE(SYS_STATE_DOOR_OPEN, TRANS_REASON_CMD);
            }
            else if (strcmp(cmd_copy, "start_debug") == 0)
            {
                FSM_SET_STATE(SYS_STATE_DEBUG, TRANS_REASON_CMD);
            }
            break;
        case SYS_STATE_DOOR_OPEN:
            if (strcmp(cmd_copy, "close_door") == 0)
            {
                fsm_context.wait_takeoff_ack = false;
                FSM_SET_STATE(SYS_STATE_DOOR_CLOSE, TRANS_REASON_CMD);
            }
            else if (strcmp(cmd_copy, "start_home") == 0 && fsm_context.flow_type == FLOW_TYPE_LANDING)
            {
                FSM_SET_STATE(SYS_STATE_HOME_RETURN, TRANS_REASON_CMD);
            }
            break;
        case SYS_STATE_HOME_RETURN:
            if (strcmp(cmd_copy, "close_door") == 0)
            {
                // close 视为归中已确认，直接进入关舱
                fsm_context.wait_home_ack = false;
                FSM_SET_STATE(SYS_STATE_DOOR_CLOSE, TRANS_REASON_CMD);
            }
            else if (strcmp(cmd_copy, "home_ack") == 0 && fsm_context.wait_home_ack)
            {
                fsm_context.wait_home_ack = false;
                FSM_SET_STATE(SYS_STATE_DOOR_CLOSE, TRANS_REASON_COMPLETE);
            }
            break;
        case SYS_STATE_FAULT:
            if (strcmp(cmd_copy, "clear_fault") == 0)
                DroneDoorFSM_ClearFault();
            break;
        case SYS_STATE_DEBUG:
            if (strncmp(cmd_copy, "motor", 5) == 0)
            {
                uint8_t motor;
                uint16_t speed, dist, accel;
                if (sscanf(cmd_copy, "motor %hhu %hu %hu %hu", &motor, &speed, &dist, &accel) == 4)
                {
                    if (motor >= AXIS_HOME_MOTOR && motor <= AXIS_DOOR_RIGHT_MOTOR
                        && speed >= DEBUG_SPEED_MIN && speed <= DEBUG_SPEED_MAX
                        && dist >= DEBUG_DISTANCE_MIN && dist <= DEBUG_DISTANCE_MAX
                        && accel >= DEBUG_ACCEL_MIN && accel <= DEBUG_ACCEL_MAX)
                    {
                        fsm_context.debug_motor = motor;
                        fsm_context.debug_speed = speed;
                        fsm_context.debug_distance = dist;
                        fsm_context.debug_acceleration = accel;
                        int64_t pulse = MM_TO_PULSE(motor, dist);
                        Alg_MoveRel(HW_AXIS_TO_ALG(motor), pulse, speed, accel, accel);
                        fsm_context.is_moving = true;
                    }
                }
            }
            else if (strncmp(cmd_copy, "center", 6) == 0)
            {
                uint16_t dist_mm = 0;
                if (sscanf(cmd_copy, "center %hu", &dist_mm) == 1 && dist_mm > 0)
                {
                    Alg_Action_Center(dist_mm);
                }
                else
                {
                    printf("Usage: center <%hu mm>\r\n",dist_mm);
                }
            }
            else if (strcmp(cmd_copy, "exit_debug") == 0)
                DroneDoorFSM_ExitDebugMode();
            break;
        default: break;
    }
}

/**
 * @brief CAN消息解析处理
 */
void DroneDoorFSM_HandleCANMessage(CAN_Message_t* msg)
{
    if (!msg || msg->id != CAN_ID_MASTER_CMD) return;

    uint8_t cmd_code = msg->data[1];
    uint8_t flow_param = msg->data[2];
    
    switch (cmd_code)
    {
        case CAN_CMD_DRONE_OPEN:
            if (fsm_context.current_state == SYS_STATE_IDLE)
            {
                fsm_context.flow_type = (flow_param == 0) ? FLOW_TYPE_TAKEOFF : FLOW_TYPE_LANDING;
                FSM_SET_STATE(SYS_STATE_DOOR_OPEN, TRANS_REASON_CMD);
            }
            break;
        case CAN_CMD_DRONE_HOME:
            if (fsm_context.current_state == SYS_STATE_DOOR_OPEN && fsm_context.flow_type == FLOW_TYPE_LANDING)
                FSM_SET_STATE(SYS_STATE_HOME_RETURN, TRANS_REASON_CMD);
            break;
        case CAN_CMD_HOME_COMPLETE_ACK:
            if (fsm_context.current_state == SYS_STATE_HOME_RETURN && fsm_context.wait_home_ack)
            {
                fsm_context.wait_home_ack = false;
                FSM_SET_STATE(SYS_STATE_DOOR_CLOSE, TRANS_REASON_COMPLETE);
            }
            break;
        case CAN_CMD_TAKEOFF_FINISH:
            if (fsm_context.current_state == SYS_STATE_DOOR_OPEN && fsm_context.flow_type == FLOW_TYPE_TAKEOFF && fsm_context.wait_takeoff_ack)
            {
                fsm_context.wait_takeoff_ack = false;
                FSM_SET_STATE(SYS_STATE_DOOR_CLOSE, TRANS_REASON_CMD);
            }
            break;
        case CAN_CMD_DRONE_CLOSE:
            if (fsm_context.current_state == SYS_STATE_DOOR_OPEN)
            {
                fsm_context.wait_takeoff_ack = false;
                FSM_SET_STATE(SYS_STATE_DOOR_CLOSE, TRANS_REASON_CMD);
            }
            break;
        case CAN_CMD_CLEAR_FAULT:
            if (fsm_context.current_state == SYS_STATE_FAULT)
            {
                DroneDoorFSM_ClearFault();
            }
            break;
        case CAN_CMD_EMERGENCY_STOP:
            DroneDoorFSM_HandleEmergencyStop();
            break;
        default: break;
    }
}

/**
 * @brief 传感器事件回调
 */
void DroneDoorFSM_HandleSensorEvent(SensorType_t sensor_type, SensorEvent_t event)
{
    switch (sensor_type)
    {
        case SENSOR_TYPE_DOOR1_CLAMP:
        case SENSOR_TYPE_DOOR2_CLAMP:
            // 门夹紧为限位开关，仅作定位/状态，不触发故障
            break;
        case SENSOR_TYPE_HOME_LIMIT:
            if (event == SENSOR_EVENT_HOME_FOUND && fsm_context.current_state == SYS_STATE_HOME_RETURN)
                fsm_context.m1_hw_pos = 0;
            break;
        case SENSOR_TYPE_MOTOR1_ALARM:
        case SENSOR_TYPE_MOTOR2_ALARM:
        case SENSOR_TYPE_MOTOR3_ALARM:
            if (event == SENSOR_EVENT_ALARM)
                FSM_CheckMotorAlarms();
            break;
        default: break;
    }
}

/**
 * @brief 急停硬件信号处理
 */
void DroneDoorFSM_HandleEmergencyStop(void)
{
    if (!fsm_context.emergency_stop_active)
    {
        fsm_context.emergency_stop_active = true;
        // 停机由 FSM_EnterFault 统一执行（FSM_StopAllMotors），避免重复
        FSM_TriggerFault(FAULT_CODE_E_STOP);
    }
}

SystemState_t DroneDoorFSM_GetCurrentState(void)
{
    return fsm_context.current_state;
}

const char* DroneDoorFSM_GetStateDescription(SystemState_t state)
{
    switch (state)
    {
        case SYS_STATE_IDLE: return "IDLE";
        case SYS_STATE_DOOR_OPEN: return "DOOR_OPEN";
        case SYS_STATE_HOME_RETURN: return "HOME_RETURN";
        case SYS_STATE_DOOR_CLOSE: return "DOOR_CLOSE";
        case SYS_STATE_FAULT: return "FAULT";
        case SYS_STATE_DEBUG: return "DEBUG";
        default: return "UNKNOWN";
    }
}

void DroneDoorFSM_SendStatusReport(void)
{
    char buf[256];
    snprintf(buf, sizeof(buf),
        "STATE:%s,FLOW:%d,FAULT:0x%04X,M1:%ld,M2:%ld,M3:%ld,WAIT_HOME:%d,WAIT_TKOFF:%d,MOVING:%d",
        DroneDoorFSM_GetStateDescription(fsm_context.current_state),
        fsm_context.flow_type, fsm_context.fault_code,
        (long)fsm_context.m1_hw_pos, (long)fsm_context.m2_hw_pos, (long)fsm_context.m3_hw_pos,
        fsm_context.wait_home_ack, fsm_context.wait_takeoff_ack, fsm_context.is_moving);
    printf("STATUS:%s\r\n", buf);
}

void DroneDoorFSM_EnterDebugMode(uint8_t motor, uint16_t speed, uint32_t distance, uint16_t acceleration)
{
    if (fsm_context.current_state != SYS_STATE_IDLE) return;
    fsm_context.debug_motor = motor;
    fsm_context.debug_speed = speed;
    fsm_context.debug_distance = distance;
    fsm_context.debug_acceleration = acceleration;
    FSM_SET_STATE(SYS_STATE_DEBUG, TRANS_REASON_DEBUG);
}

void DroneDoorFSM_ExitDebugMode(void)
{
    if (fsm_context.current_state == SYS_STATE_DEBUG)
        FSM_SET_STATE(SYS_STATE_IDLE, TRANS_REASON_CMD);
}

void DroneDoorFSM_ClearFault(void)
{
    if (fsm_context.current_state == SYS_STATE_FAULT)
    {
        fsm_context.fault_code = FAULT_CODE_NONE;
        fsm_context.collision_detected = false;
        fsm_context.emergency_stop_active = false;
        fsm_context.fault_cleared = true;
        FSM_SET_STATE(SYS_STATE_IDLE, TRANS_REASON_CMD);
    }
}

uint16_t DroneDoorFSM_GetFaultCode(void)
{
    return fsm_context.fault_code;
}

bool DroneDoorFSM_CheckEmergencyStop(void)
{
    return fsm_context.emergency_stop_active;
}

void DroneDoorFSM_SetMotionParams(uint16_t center_dist_mm, uint16_t open_speed_pps,
                                   uint16_t close_speed_pps, uint16_t accel_pps_s,
                                   uint16_t door_open_pos_mm, uint16_t center_push_speed_pps,
                                   uint16_t home_search_speed_pps)
{
    fsm_context.home_target_mm = center_dist_mm;
    fsm_context.user_door_open_speed_pps = open_speed_pps;
    fsm_context.user_door_close_speed_pps = close_speed_pps;
    fsm_context.user_door_accel_pps_s = accel_pps_s;
    fsm_context.door_open_pos_mm = door_open_pos_mm;
    fsm_context.center_push_speed_pps = center_push_speed_pps;
    fsm_context.home_search_speed_pps = home_search_speed_pps;
    // 归中速度同步到算法层
    Alg_SetCenterSpeeds(home_search_speed_pps, center_push_speed_pps);
    printf("Motion params updated: dist=%dmm, open=%dpps, close=%dpps, accel=%dpps/s, "
           "open_pos=%dmm, push=%dpps, home=%dpps\r\n",
           center_dist_mm, open_speed_pps, close_speed_pps, accel_pps_s,
           door_open_pos_mm, center_push_speed_pps, home_search_speed_pps);
}

void DroneDoorFSM_GetMotionParams(uint16_t *center_dist_mm, uint16_t *open_speed_pps,
                                   uint16_t *close_speed_pps, uint16_t *accel_pps_s,
                                   uint16_t *door_open_pos_mm, uint16_t *center_push_speed_pps,
                                   uint16_t *home_search_speed_pps)
{
    if (center_dist_mm)  *center_dist_mm  = fsm_context.home_target_mm;
    if (open_speed_pps)  *open_speed_pps  = fsm_context.user_door_open_speed_pps;
    if (close_speed_pps) *close_speed_pps = fsm_context.user_door_close_speed_pps;
    if (accel_pps_s)     *accel_pps_s     = fsm_context.user_door_accel_pps_s;
    if (door_open_pos_mm)    *door_open_pos_mm    = fsm_context.door_open_pos_mm;
    if (center_push_speed_pps) *center_push_speed_pps = fsm_context.center_push_speed_pps;
    if (home_search_speed_pps) *home_search_speed_pps = fsm_context.home_search_speed_pps;
}

/**
 * @brief 设置归中推出方向（0=反向推出, 1=正向推出），立即应用
 */
void DroneDoorFSM_SetCenterDirection(uint8_t direction)
{
    fsm_context.center_direction = (uint8_t)(direction & 0x01);
    Alg_SetCenterDirection(fsm_context.center_direction != 0);
    printf("Center direction set to %s\r\n",
           fsm_context.center_direction ? "FORWARD" : "BACKWARD");
}

/**
 * @brief 读取归中推出方向（0=反向推出, 1=正向推出）
 */
uint8_t DroneDoorFSM_GetCenterDirection(void)
{
    return fsm_context.center_direction;
}

void DroneDoorFSM_SetAxisMaxSpeeds(uint16_t m1_pps, uint16_t m2_pps, uint16_t m3_pps)
{
    fsm_context.motor_max_speed[0] = m1_pps;
    fsm_context.motor_max_speed[1] = m2_pps;
    fsm_context.motor_max_speed[2] = m3_pps;
    Alg_SetAxisMaxSpeed(0, m1_pps);
    Alg_SetAxisMaxSpeed(1, m2_pps);
    Alg_SetAxisMaxSpeed(2, m3_pps);
    printf("Axis max speeds set: M1=%d, M2=%d, M3=%d PPS\r\n", m1_pps, m2_pps, m3_pps);
}

void DroneDoorFSM_GetAxisMaxSpeeds(uint16_t *m1_pps, uint16_t *m2_pps, uint16_t *m3_pps)
{
    if (m1_pps) *m1_pps = fsm_context.motor_max_speed[0];
    if (m2_pps) *m2_pps = fsm_context.motor_max_speed[1];
    if (m3_pps) *m3_pps = fsm_context.motor_max_speed[2];
}

/* 状态流转核心函数 */
static void FSM_TransitionState(SystemState_t new_state, TransitionReason_t reason)
{
    if (new_state == fsm_context.current_state)
    {
        fsm_context.trans_reason = reason;
        return;
    }
    // 退出旧状态
    switch (fsm_context.current_state)
    {
        case SYS_STATE_IDLE: FSM_ExitIdle(); break;
        case SYS_STATE_DOOR_OPEN: FSM_ExitDoorOpen(); break;
        case SYS_STATE_HOME_RETURN: FSM_ExitHomeReturn(); break;
        case SYS_STATE_DOOR_CLOSE: FSM_ExitDoorClose(); break;
        case SYS_STATE_FAULT: FSM_ExitFault(); break;
        case SYS_STATE_DEBUG: FSM_ExitDebug(); break;
        default: break;
    }
    fsm_context.previous_state = fsm_context.current_state;
    fsm_context.current_state = new_state;
    fsm_context.trans_reason = reason;
    fsm_context.state_enter_time = HAL_GetTick();
    // 进入新状态
    switch (fsm_context.current_state)
    {
        case SYS_STATE_IDLE: FSM_EnterIdle(); break;
        case SYS_STATE_DOOR_OPEN: FSM_EnterDoorOpen(); break;
        case SYS_STATE_HOME_RETURN: FSM_EnterHomeReturn(); break;
        case SYS_STATE_DOOR_CLOSE: FSM_EnterDoorClose(); break;
        case SYS_STATE_FAULT: FSM_EnterFault(); break;
        case SYS_STATE_DEBUG: FSM_EnterDebug(); break;
        default: break;
    }
}

/* 状态业务逻辑 */
static void FSM_StateIdle(void)
{
    // 空闲无运动逻辑
}

static void FSM_StateDoorOpen(void)
{
    if (fsm_context.door_opened) {
        return;   // 等待外部指令（home 或 close）
    }

    uint32_t now = HAL_GetTick();
    if (FSM_TIMEOUT(now, DOOR_MOVE_TIMEOUT))
    {
        FSM_TriggerFault(FAULT_CODE_TIMEOUT);
        return;
    }

    if (FSM_CheckAllCollision()) return;

    // 未启动同步运动
    if (!fsm_context.is_moving)
    {
        if(fsm_context.emergency_stop_active || fsm_context.fault_code != FAULT_CODE_NONE)
            return;

        int64_t target_pulse[3] = {0};
        target_pulse[HW_AXIS_TO_ALG(AXIS_DOOR_LEFT_MOTOR)] = MM_TO_PULSE(AXIS_DOOR_LEFT_MOTOR, fsm_context.door_open_pos_mm);
        target_pulse[HW_AXIS_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)] = MM_TO_PULSE(AXIS_DOOR_RIGHT_MOTOR, fsm_context.door_open_pos_mm);
        Alg_SyncMove(target_pulse, fsm_context.user_door_open_speed_pps,
                     fsm_context.user_door_accel_pps_s, fsm_context.user_door_accel_pps_s);
        fsm_context.is_moving = true;
    }

    bool pos_done = FSM_IsAxisMotionDone(AXIS_DOOR_LEFT_MOTOR) && FSM_IsAxisMotionDone(AXIS_DOOR_RIGHT_MOTOR);
    bool sensor_done = SensorDetect_IsDoorOpen(1) || SensorDetect_IsDoorOpen(2);  // 任一扇到位即算完成
    // 判断双门同步到位
    if (pos_done || sensor_done) 
    {
        fsm_context.is_moving = false;
        fsm_context.door_opened = true;
        uint8_t axis_mask = (1 << HW_AXIS_TO_ALG(AXIS_DOOR_LEFT_MOTOR)) | 
                         (1 << HW_AXIS_TO_ALG(AXIS_DOOR_RIGHT_MOTOR));
        int64_t targets[3] = {
            0,
            MM_TO_PULSE(AXIS_DOOR_LEFT_MOTOR, fsm_context.door_open_pos_mm),
            MM_TO_PULSE(AXIS_DOOR_RIGHT_MOTOR, fsm_context.door_open_pos_mm)
        };
        bool correct_pos = sensor_done;
        Alg_ForceCompleteSync(axis_mask, targets, correct_pos);
        CAN_Comm_ReportDoorSensor(DOOR_1, DOOR_SENSOR_OPEN);
        CAN_Comm_ReportDoorSensor(DOOR_2, DOOR_SENSOR_OPEN);
        // 流程分流
        if (fsm_context.flow_type == FLOW_TYPE_TAKEOFF)
            fsm_context.wait_takeoff_ack = true;
    }
}

static void FSM_StateHomeReturn(void)
{

    // 仅未在运动、未失败、且尚未归中完成(未置 wait_home_ack) 时才触发一次归中
    if (!fsm_context.is_moving && !fsm_context.home_centering_failed && !fsm_context.wait_home_ack) {
        // 从上下文中获取目标距离
        Alg_Action_Center(fsm_context.home_target_mm);
        fsm_context.is_moving = true;
        fsm_context.state_enter_time = HAL_GetTick();
    }

    // 归中失败（右限位触发）：非报警/急停，等待上位处理
    if (Alg_IsHomeRightLimitHit()) {
        Alg_ClearHomeRightLimitFlag();
        fsm_context.is_moving = false;
        fsm_context.home_centering_failed = true;
        printf("HOME_RETURN failed: M1 right limit hit, waiting for retry\r\n");
        return;
    }

    // 检查是否完成（归中失败时不置 wait_home_ack）
    if (Alg_GetState(0) == ALG_STATE_IDLE && !fsm_context.home_centering_failed) {
        fsm_context.is_moving = false;
        fsm_context.wait_home_ack = true; 
    }

    // 超时保护（归中失败时不触发超时故障）
    if (!fsm_context.home_centering_failed &&
        (HAL_GetTick() - fsm_context.state_enter_time > HOME_MOVE_TIMEOUT)) {
        FSM_TriggerFault(FAULT_CODE_TIMEOUT);
    }
}

static void FSM_StateDoorClose(void)
{
    if (fsm_context.door_closed) {
        return;   // 等待外部指令（home 或 close）
    }

    uint32_t now = HAL_GetTick();
    if (FSM_TIMEOUT(now, DOOR_MOVE_TIMEOUT))
    {
        FSM_TriggerFault(FAULT_CODE_TIMEOUT);
        return;
    }
    if (FSM_CheckAllCollision()) return;

    if (!fsm_context.is_moving)
    {
        int64_t target_pulse[3] = {0};
        target_pulse[HW_AXIS_TO_ALG(AXIS_DOOR_LEFT_MOTOR)] = MM_TO_PULSE(AXIS_DOOR_LEFT_MOTOR, DOOR_CLOSE_POS_MM);
        target_pulse[HW_AXIS_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)] = MM_TO_PULSE(AXIS_DOOR_RIGHT_MOTOR, DOOR_CLOSE_POS_MM);
        Alg_SyncMove(target_pulse, fsm_context.user_door_close_speed_pps,
                     fsm_context.user_door_accel_pps_s, fsm_context.user_door_accel_pps_s);
        fsm_context.is_moving = true;
    }

    bool pos_done = FSM_IsAxisMotionDone(AXIS_DOOR_LEFT_MOTOR) && FSM_IsAxisMotionDone(AXIS_DOOR_RIGHT_MOTOR);
    bool sensor_done = SensorDetect_IsDoorClamped(1) || SensorDetect_IsDoorClamped(2);  // 任一扇夹紧即算完成

    if (pos_done || sensor_done) 
    {
        fsm_context.is_moving = false;
        fsm_context.door_closed = true;
        uint8_t axis_mask = (1 << HW_AXIS_TO_ALG(AXIS_DOOR_LEFT_MOTOR)) | 
                         (1 << HW_AXIS_TO_ALG(AXIS_DOOR_RIGHT_MOTOR));
        int64_t targets[3] = {0, 0, 0}; // 关门目标为 0
        bool correct_pos = sensor_done;  // 传感器触发时修正位置
        Alg_ForceCompleteSync(axis_mask, targets, correct_pos);
        CAN_Comm_ReportDoorSensor(DOOR_1, DOOR_SENSOR_CLOSED);
        CAN_Comm_ReportDoorSensor(DOOR_2, DOOR_SENSOR_CLOSED);
        FSM_SET_STATE(SYS_STATE_IDLE, TRANS_REASON_COMPLETE);
    }
}

static void FSM_StateFault(void)
{
    if (fsm_context.fault_code == FAULT_CODE_NONE) {
        FSM_SET_STATE(SYS_STATE_IDLE, TRANS_REASON_CMD);
        return;
    }

    if (!fsm_context.emergency_stop_active && fsm_context.fault_code == FAULT_CODE_E_STOP) {
        printf("FSM: Emergency stop released, auto clearing fault.\r\n");
        DroneDoorFSM_ClearFault();
        return;
    }

    // FSM_StopAllMotors();
    // CAN_Comm_ReportFault(fsm_context.fault_code);
}

static void FSM_StateDebug(void)
{
    if (FSM_CheckAllCollision() || FSM_CheckMotorAlarms())
    {
        FSM_TriggerFault(FAULT_CODE_COLLISION);
        return;
    }
    if (fsm_context.is_moving && FSM_IsAxisMotionDone(fsm_context.debug_motor))
        fsm_context.is_moving = false;
}

/* 状态进入函数 */
static void FSM_EnterIdle(void)
{
    printf("Enter IDLE\r\n");
    // 停机统一由各状态 Exit 函数执行，进入 IDLE 不再重复停止
    fsm_context.flow_type = FLOW_TYPE_NONE;
    fsm_context.wait_home_ack = false;
    fsm_context.wait_takeoff_ack = false;
    fsm_context.is_moving = false;
}

static void FSM_EnterDoorOpen(void)
{
    printf("Enter DOOR_OPEN, Flow:%d\r\n", fsm_context.flow_type);
    fsm_context.is_moving = false;
    fsm_context.door_opened = false;
}

static void FSM_EnterHomeReturn(void)
{
    printf("Enter HOME_RETURN\r\n");
    fsm_context.is_moving = false;
    fsm_context.wait_home_ack = false;
    fsm_context.home_centering_failed = false;
    Alg_ClearHomeRightLimitFlag();
}

static void FSM_EnterDoorClose(void)
{
    printf("Enter DOOR_CLOSE\r\n");
    fsm_context.is_moving = false;
    fsm_context.door_closed = false;
}

static void FSM_EnterFault(void)
{
    printf("Enter FAULT Code:0x%04X\r\n", fsm_context.fault_code);
    fsm_context.emergency_stop_active = true;
    fsm_context.is_moving = false;
    FSM_StopAllMotors();
    CAN_Comm_ReportFault(fsm_context.fault_code);
}

static void FSM_EnterDebug(void)
{
    printf("Enter DEBUG\r\n");
    fsm_context.is_moving = false;
}

/* 状态退出函数 */
static void FSM_ExitIdle(void)  { printf("Exit IDLE\r\n"); }
static void FSM_ExitDoorOpen(void) { Alg_StopAll(false); printf("Exit DOOR_OPEN\r\n"); }
static void FSM_ExitHomeReturn(void) { Alg_StopAll(false); printf("Exit HOME_RETURN\r\n"); }
static void FSM_ExitDoorClose(void) { Alg_StopAll(false); printf("Exit DOOR_CLOSE\r\n"); }
static void FSM_ExitFault(void)
{
    printf("Exit FAULT\r\n");
    fsm_context.emergency_stop_active = false;
    fsm_context.fault_cleared = true;
    fsm_context.fault_code = FAULT_CODE_NONE;
}
static void FSM_ExitDebug(void)
{
    Alg_StopAll(true);
    printf("Exit DEBUG\r\n");
}

/* 底层辅助工具函数 */
static void FSM_RefreshAxisPos(void)
{
    AxisAlg_t* axis1 = Alg_GetAxisStatus(HW_AXIS_TO_ALG(AXIS_HOME_MOTOR));
    AxisAlg_t* axis2 = Alg_GetAxisStatus(HW_AXIS_TO_ALG(AXIS_DOOR_LEFT_MOTOR));
    AxisAlg_t* axis3 = Alg_GetAxisStatus(HW_AXIS_TO_ALG(AXIS_DOOR_RIGHT_MOTOR));
    fsm_context.m1_hw_pos = axis1->current_pulse;
    fsm_context.m2_hw_pos = axis2->current_pulse;
    fsm_context.m3_hw_pos = axis3->current_pulse;
}

static bool FSM_IsAxisMotionDone(uint8_t hw_axis)
{
    AxisAlg_t* axis = Alg_GetAxisStatus(HW_AXIS_TO_ALG(hw_axis));
    return (axis->state == ALG_STATE_IDLE);
}

static void FSM_TriggerFault(uint16_t fault_code)
{
    fsm_context.fault_code = fault_code;
    fsm_context.fault_cleared = true;
    FSM_SET_STATE(SYS_STATE_FAULT, TRANS_REASON_FAULT);
}

static bool FSM_CheckAllCollision(void)
{
    // 遍历 EXT2~EXT10，检查是否有任何碰撞传感器被触发
    for (SensorType_t t = SENSOR_TYPE_EXT2; t < SENSOR_TYPE_COUNT; t++) {
        SensorStatus_t* s = SensorDetect_GetSensorStatus(t);
        if (s && s->state == SENSOR_STATE_TRIGGERED) {
            fsm_context.collision_detected = true;
            return true;
        }
    }
    fsm_context.collision_detected = false;
    return false;
}

static bool FSM_CheckMotorAlarms(void)
{
    return SensorDetect_IsMotorAlarm(1) || 
           SensorDetect_IsMotorAlarm(2) || 
           SensorDetect_IsMotorAlarm(3);
}

static bool FSM_CheckEmergencyStop(void)
{
    return fsm_context.emergency_stop_active;
}

static void FSM_StopAllMotors(void)
{
    Alg_StopAll(true);
    fsm_context.is_moving = false;
}

/**
 * @brief   系统级紧急停止（硬件故障触发）
 * @note    此函数用于处理不可恢复的严重故障（如电机过载、碰撞传感器触发等），
 *          会立即切断所有电机使能并进入不可自动恢复的故障状态。
 * @retval  无
 */
void EmergencyStopAllMotors(void)
{
    printf("EMERGENCY STOP!\r\n");
    // 停机由 HandleEmergencyStop -> FSM_EnterFault 统一执行（停止脉冲输出）
    DroneDoorFSM_HandleEmergencyStop();
}

/**
 * @brief  执行急停动作（停止脉冲，保持使能）
 * @retval None
 */
void EmergencyStop_Activate(void)
{
    // 停机统一由状态机故障处理完成（HandleEmergencyStop -> FSM_EnterFault -> Alg_StopAll）
    // 避免与 FSM_EnterFault 重复停机
    DroneDoorFSM_HandleEmergencyStop();
}

/**
 * @brief  急停释放后的自动恢复
 * @retval None
 */
void EmergencyStop_Release(void)
{
    // 清除急停标志
    fsm_context.emergency_stop_active = false;
    
    // 清除故障码（FAULT -> IDLE，FSM_EnterIdle 已统一停机，避免重复）
    DroneDoorFSM_ClearFault();
    
    printf("Emergency stop released, system back to IDLE.\r\n");
}