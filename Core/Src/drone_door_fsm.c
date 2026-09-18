/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    drone_door_fsm.c
  * @brief   无人机起降舱门控制系统 - 对外门面实现
  *
  *          本文件只做"入口转发 + 业务参数读写"，状态机核心逻辑
  *          （转移表/事件分发/状态处理）见 fsm_core.c / fsm_states.c。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "drone_door_fsm.h"
#include "fsm_core.h"
#include "fsm_states.h"
#include "motion_alg.h"
#include "center_fsm.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "param_storage.h"
#include "motor_control.h"
#include "log_system.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* Private variables ---------------------------------------------------------*/
static bool s_facade_initialized = false;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* ====================== 初始化 ====================== */
void DroneDoorFSM_Init(void)
{
    if (s_facade_initialized) return;

    /* 状态机核心初始化 */
    FSM_Init();

    FSM_Context_t* c = FSM_GetContext();

    /* ---- 运动参数默认值 ---- */
    c->user_door_open_speed_pps  = DOOR_MOVE_SPEED_MM_S;
    c->user_door_close_speed_pps = DOOR_MOVE_SPEED_MM_S;
    c->user_door_accel_pps_s     = DOOR_ACCEL_DEFAULT;
    c->center_push_speed_pps     = 3000;
    c->home_search_speed_pps     = 3000;
    c->center_direction          = 1;

    /* ---- 从 EEPROM 加载用户参数 ---- */
    uint16_t val;
    if (ParamStorage_Read(PARAM_ID_DOOR_SPEED,      &val, sizeof(val)) == STORAGE_OK) c->user_door_open_speed_pps = val;
    if (ParamStorage_Read(PARAM_ID_DOOR_CLOSE_SPEED,&val, sizeof(val)) == STORAGE_OK) c->user_door_close_speed_pps = val;
    if (ParamStorage_Read(PARAM_ID_ACCELERATION,    &val, sizeof(val)) == STORAGE_OK) c->user_door_accel_pps_s = val;
    if (ParamStorage_Read(PARAM_ID_CENTER_PUSH_SPEED,&val,sizeof(val)) == STORAGE_OK) c->center_push_speed_pps = val;
    if (ParamStorage_Read(PARAM_ID_HOME_SEARCH_SPEED,&val,sizeof(val)) == STORAGE_OK) c->home_search_speed_pps = val;
    if (ParamStorage_Read(PARAM_ID_CENTER_DIR,      &val, sizeof(val)) == STORAGE_OK) c->center_direction = (uint8_t)(val & 0x01);

    /* 同步归中方向：Center_Dir 为唯一方向参数，同时注入归中状态机与标定回零
     * （方向语义：走向左限位所需的 DIR 电平） */
    CenterFSM_SetDirection(c->center_direction != 0);
    Alg_SetM1HomeDirection(c->center_direction != 0);

    /* ---- 加载各轴系统参数（最大速度/默认方向） ---- */
    SystemParameters_t sys_p;
    if (ParamStorage_GetSystemParams(&sys_p) == STORAGE_OK)
    {
        for (uint8_t a = 0; a < 3; a++)
        {
            c->motor_max_speed[a] = (uint16_t)sys_p.motor_max_speeds[a];
            Alg_SetAxisMaxSpeed(a, sys_p.motor_max_speeds[a]);
            MC_SetDir(a + 1, sys_p.default_motor_directions[a] != 0);
        }
    }
    else
    {
        for (uint8_t a = 0; a < 3; a++)
        {
            c->motor_max_speed[a] = 50000;
            Alg_SetAxisMaxSpeed(a, 50000);
        }
    }

    s_facade_initialized = true;

    /* 把业务运动速度注入标定/回零路径，保证“标定时的机械行为 = 业务时的机械行为” */
    Alg_SetCalibMotionParams(c->user_door_open_speed_pps,
                             c->user_door_close_speed_pps,
                             c->user_door_accel_pps_s);

    /* M1 标定/回零速度：复用归中自适应参数，与门轴解耦（M1 行程远长于门轴） */
    {
        uint16_t m1_pps = 2000, m1_acc = 1000;
        if (ParamStorage_Read(PARAM_ID_CENTER_FREQ_HIGH, &val, sizeof(val)) == STORAGE_OK) m1_pps = val;
        if (ParamStorage_Read(PARAM_ID_CENTER_MAX_ACCEL, &val, sizeof(val)) == STORAGE_OK) m1_acc = val;
        Alg_SetM1CalibSpeed(m1_pps, m1_acc);
    }

    LOG_INI("Drone Door FSM facade initialized");
}

void DroneDoorFSM_Process(void)
{
    FSM_Process();
}

/* ====================== 命令/事件入口 ====================== */

/**
 * @brief 兼容旧接口：字符串命令 → 事件
 * @note  新架构中业务命令统一走命令表（cmd_table.c），本接口仅供 CAN 内部
 *        流程命令（home_ack/takeoff_ack 等）与旧调用方兼容使用。
 */
void DroneDoorFSM_HandleCommand(const char* cmd)
{
    if (!cmd || cmd[0] == '\0') return;

    if      (strcmp(cmd, "open_land")    == 0) FSM_DispatchEvent(EVT_OPEN_LANDING, (FsmEventParam_t){0});
    else if (strcmp(cmd, "open_takeoff") == 0) FSM_DispatchEvent(EVT_OPEN_TAKEOFF, (FsmEventParam_t){0});
    else if (strcmp(cmd, "close_door")   == 0) FSM_DispatchEvent(EVT_CLOSE,        (FsmEventParam_t){0});
    else if (strcmp(cmd, "start_home")   == 0) FSM_DispatchEvent(EVT_HOME_CMD,     (FsmEventParam_t){0});
    else if (strcmp(cmd, "home_ack")     == 0) FSM_DispatchEvent(EVT_HOME_ACK,     (FsmEventParam_t){0});
    else if (strcmp(cmd, "takeoff_ack")  == 0) FSM_DispatchEvent(EVT_TAKEOFF_ACK,  (FsmEventParam_t){0});
    else if (strcmp(cmd, "start_debug")  == 0) FSM_DispatchEvent(EVT_ENTER_DEBUG,  (FsmEventParam_t){0});
    else if (strcmp(cmd, "exit_debug")   == 0) FSM_DispatchEvent(EVT_EXIT_DEBUG,   (FsmEventParam_t){0});
    else if (strcmp(cmd, "clear_fault")  == 0) FSM_DispatchEvent(EVT_CLEAR_FAULT,  (FsmEventParam_t){0});
    else if (strncmp(cmd, "motor", 5) == 0 || strncmp(cmd, "center", 6) == 0) {
        /* DEBUG 态旁路命令统一由命令表处理，此处忽略 */
    }
    else {
        LOG_FSM_DBG("HandleCommand: unknown cmd %s", cmd);
    }
}

void DroneDoorFSM_HandleCANMessage(CAN_Message_t* msg)
{
    if (!msg || msg->id == 0) return;

    uint8_t cmd_code = msg->data[1];
    uint8_t flow_param = msg->data[2];

    switch (cmd_code)
    {
        case CAN_CMD_DRONE_OPEN:
            /* flow_param: 0=TAKEOFF, 非0=LANDING（CAN 协议不变） */
            FSM_DispatchEvent((flow_param == 0) ? EVT_OPEN_TAKEOFF : EVT_OPEN_LANDING,
                              (FsmEventParam_t){0});
            break;
        case CAN_CMD_DRONE_HOME:
            FSM_DispatchEvent(EVT_HOME_CMD, (FsmEventParam_t){0});
            break;
        case CAN_CMD_HOME_COMPLETE_ACK:
            FSM_DispatchEvent(EVT_HOME_ACK, (FsmEventParam_t){0});
            break;
        case CAN_CMD_TAKEOFF_FINISH:
            FSM_DispatchEvent(EVT_TAKEOFF_ACK, (FsmEventParam_t){0});
            break;
        case CAN_CMD_DRONE_CLOSE:
            FSM_DispatchEvent(EVT_CLOSE, (FsmEventParam_t){0});
            break;
        case CAN_CMD_CLEAR_FAULT:
            FSM_DispatchEvent(EVT_CLEAR_FAULT, (FsmEventParam_t){0});
            break;
        case CAN_CMD_EMERGENCY_STOP:
            DroneDoorFSM_HandleEmergencyStop();
            break;
        default:
            break;
    }
}

void DroneDoorFSM_HandleSensorEvent(SensorType_t sensor_type, SensorEvent_t event)
{
    switch (sensor_type)
    {
        case SENSOR_TYPE_DOOR1_CLAMP:
        case SENSOR_TYPE_DOOR2_CLAMP:
            /* 门夹紧为限位开关，仅作定位/状态，不触发故障 */
            break;
        case SENSOR_TYPE_HOME_LIMIT:
            if (event == SENSOR_EVENT_HOME_FOUND && FSM_GetState() == SYS_STATE_HOME_CENTERING) {
                FSM_GetContext()->m1_hw_pos = 0;
            }
            break;
        case SENSOR_TYPE_MOTOR1_ALARM:
        case SENSOR_TYPE_MOTOR2_ALARM:
        case SENSOR_TYPE_MOTOR3_ALARM:
            if (event == SENSOR_EVENT_ALARM) {
                FSM_DispatchEvent(EVT_MOTOR_ALARM, (FsmEventParam_t){0});
            }
            break;
        default:
            break;
    }
}

void DroneDoorFSM_HandleEmergencyStop(void)
{
    FSM_Context_t* c = FSM_GetContext();
    if (!c->emergency_stop_active) {
        c->emergency_stop_active = true;
        FSM_DispatchEvent(EVT_ESTOP, (FsmEventParam_t){0});
    }
}

/* ====================== 状态查询 ====================== */
SystemState_t DroneDoorFSM_GetCurrentState(void)
{
    return FSM_GetState();
}

const char* DroneDoorFSM_GetStateDescription(SystemState_t state)
{
    return FSM_StateToString(state);
}

void DroneDoorFSM_SendStatusReport(void)
{
    FSM_Context_t* c = FSM_GetContext();
    char buf[256];
    snprintf(buf, sizeof(buf),
        "STATE:%s,FLOW:%d,FAULT:0x%04X,M1:%ld,M2:%ld,M3:%ld,ESTOP:%d,MOVING:%d",
        FSM_StateToString(c->current_state),
        (int)c->flow_type, c->fault_code,
        (long)c->m1_hw_pos, (long)c->m2_hw_pos, (long)c->m3_hw_pos,
        c->emergency_stop_active ? 1 : 0,
        (c->current_state == SYS_STATE_DOOR_OPENING ||
         c->current_state == SYS_STATE_HOME_CENTERING ||
         c->current_state == SYS_STATE_DOOR_CLOSING) ? 1 : 0);
    printf("STATUS:%s\r\n", buf);
}

/* ====================== 调试模式 ====================== */
void DroneDoorFSM_EnterDebugMode(uint8_t motor, uint16_t speed, uint32_t distance, uint16_t acceleration)
{
    if (FSM_GetState() != SYS_STATE_IDLE) return;
    FSM_Context_t* c = FSM_GetContext();
    c->debug_motor = motor;
    c->debug_speed = speed;
    c->debug_distance = distance;
    c->debug_acceleration = acceleration;
    FSM_DispatchEvent(EVT_ENTER_DEBUG, (FsmEventParam_t){0});
}

void DroneDoorFSM_ExitDebugMode(void)
{
    FSM_DispatchEvent(EVT_EXIT_DEBUG, (FsmEventParam_t){0});
}

void DroneDoorFSM_ClearFault(void)
{
    if (FSM_GetState() == SYS_STATE_FAULT) {
        FSM_DispatchEvent(EVT_CLEAR_FAULT, (FsmEventParam_t){0});
    }
}

/* ====================== 故障/急停查询 ====================== */
uint16_t DroneDoorFSM_GetFaultCode(void)
{
    return FSM_GetContext()->fault_code;
}

bool DroneDoorFSM_CheckEmergencyStop(void)
{
    return FSM_GetContext()->emergency_stop_active;
}

/* ====================== 业务参数读写 ====================== */
void DroneDoorFSM_SetMotionParams(uint16_t open_speed_pps, uint16_t close_speed_pps,
                                   uint16_t accel_pps_s, uint16_t center_push_speed_pps,
                                   uint16_t home_search_speed_pps)
{
    FSM_Context_t* c = FSM_GetContext();
    c->user_door_open_speed_pps  = open_speed_pps;
    c->user_door_close_speed_pps = close_speed_pps;
    c->user_door_accel_pps_s     = accel_pps_s;
    c->center_push_speed_pps = center_push_speed_pps;
    c->home_search_speed_pps = home_search_speed_pps;
    /* 注：center_push/home_search 速度已由归中自适应参数(Center_Freq_*)接管，
     *      此处仅保留字段以兼容 UI 读写 */
    printf("Motion params updated: open=%dpps, close=%dpps, accel=%dpps/s, "
           "push=%dpps, home=%dpps\r\n",
           open_speed_pps, close_speed_pps, accel_pps_s,
           center_push_speed_pps, home_search_speed_pps);

    /* 同步到标定/回零路径，保证“标定时的机械行为 = 业务时的机械行为” */
    Alg_SetCalibMotionParams(c->user_door_open_speed_pps,
                             c->user_door_close_speed_pps,
                             c->user_door_accel_pps_s);
}

/**
 * @brief  从 Flash 重新加载全部「运动参数」并立即生效
 * @note   供 param_set 直接改写 Flash 后调用（无需重启）；
 *         同时把新速度注入标定/回零路径，保证两者一致。
 *         覆盖：开门/关门速度、加减速度、归中推出速度、回零搜索速度、各轴最大速度。
 */
void DroneDoorFSM_ReloadMotionParams(void)
{
    FSM_Context_t* c = FSM_GetContext();
    uint16_t val;
    uint32_t v32;

    if (ParamStorage_Read(PARAM_ID_DOOR_SPEED,       &val, sizeof(val)) == STORAGE_OK) c->user_door_open_speed_pps  = val;
    if (ParamStorage_Read(PARAM_ID_DOOR_CLOSE_SPEED, &val, sizeof(val)) == STORAGE_OK) c->user_door_close_speed_pps = val;
    if (ParamStorage_Read(PARAM_ID_ACCELERATION,     &val, sizeof(val)) == STORAGE_OK) c->user_door_accel_pps_s     = val;
    if (ParamStorage_Read(PARAM_ID_CENTER_PUSH_SPEED,&val, sizeof(val)) == STORAGE_OK) c->center_push_speed_pps     = val;
    if (ParamStorage_Read(PARAM_ID_HOME_SEARCH_SPEED,&val, sizeof(val)) == STORAGE_OK) c->home_search_speed_pps     = val;

    /* 各轴最大速度：同步刷新算法层限速（M2/M3 一致性由 param_set 的镜像写入保证） */
    for (uint8_t a = 0; a < 3; a++) {
        uint16_t id = (uint16_t)(PARAM_ID_MOTOR1_MAX_SPEED + a);
        if (ParamStorage_Read(id, &v32, sizeof(v32)) == STORAGE_OK) {
            c->motor_max_speed[a] = (uint16_t)v32;
            Alg_SetAxisMaxSpeed(a, v32);
        }
    }

    Alg_SetCalibMotionParams(c->user_door_open_speed_pps,
                             c->user_door_close_speed_pps,
                             c->user_door_accel_pps_s);

    /* M1 标定/回零速度：复用归中自适应参数 Center_Freq_High / Center_Max_Accel */
    uint16_t m1_pps = 2000, m1_acc = 1000;
    if (ParamStorage_Read(PARAM_ID_CENTER_FREQ_HIGH, &val, sizeof(val)) == STORAGE_OK) m1_pps = val;
    if (ParamStorage_Read(PARAM_ID_CENTER_MAX_ACCEL, &val, sizeof(val)) == STORAGE_OK) m1_acc = val;
    Alg_SetM1CalibSpeed(m1_pps, m1_acc);

    printf("Motion params reloaded: open=%upps, close=%upps, accel=%upps/s, "
           "push=%upps, home=%upps, max=%u/%u/%u, M1calib=%u/%u\r\n",
           c->user_door_open_speed_pps, c->user_door_close_speed_pps, c->user_door_accel_pps_s,
           c->center_push_speed_pps, c->home_search_speed_pps,
           c->motor_max_speed[0], c->motor_max_speed[1], c->motor_max_speed[2],
           m1_pps, m1_acc);
}

void DroneDoorFSM_GetMotionParams(uint16_t *open_speed_pps, uint16_t *close_speed_pps,
                                   uint16_t *accel_pps_s, uint16_t *center_push_speed_pps,
                                   uint16_t *home_search_speed_pps)
{
    FSM_Context_t* c = FSM_GetContext();
    if (open_speed_pps)     *open_speed_pps     = c->user_door_open_speed_pps;
    if (close_speed_pps)    *close_speed_pps    = c->user_door_close_speed_pps;
    if (accel_pps_s)        *accel_pps_s        = c->user_door_accel_pps_s;
    if (center_push_speed_pps) *center_push_speed_pps = c->center_push_speed_pps;
    if (home_search_speed_pps) *home_search_speed_pps = c->home_search_speed_pps;
}

void DroneDoorFSM_SetCenterDirection(uint8_t direction)
{
    FSM_Context_t* c = FSM_GetContext();
    c->center_direction = (uint8_t)(direction & 0x01);
    CenterFSM_SetDirection(c->center_direction != 0);
    Alg_SetM1HomeDirection(c->center_direction != 0);
    printf("Center direction set to %s\r\n",
           c->center_direction ? "FORWARD" : "BACKWARD");
}

uint8_t DroneDoorFSM_GetCenterDirection(void)
{
    return FSM_GetContext()->center_direction;
}

void DroneDoorFSM_SetAxisMaxSpeeds(uint16_t m1_pps, uint16_t m2_pps, uint16_t m3_pps)
{
    FSM_Context_t* c = FSM_GetContext();
    c->motor_max_speed[0] = m1_pps;
    c->motor_max_speed[1] = m2_pps;
    c->motor_max_speed[2] = m3_pps;
    Alg_SetAxisMaxSpeed(0, m1_pps);
    Alg_SetAxisMaxSpeed(1, m2_pps);
    Alg_SetAxisMaxSpeed(2, m3_pps);
    printf("Axis max speeds set: M1=%d, M2=%d, M3=%d PPS\r\n", m1_pps, m2_pps, m3_pps);
}

void DroneDoorFSM_GetAxisMaxSpeeds(uint16_t *m1_pps, uint16_t *m2_pps, uint16_t *m3_pps)
{
    FSM_Context_t* c = FSM_GetContext();
    if (m1_pps) *m1_pps = c->motor_max_speed[0];
    if (m2_pps) *m2_pps = c->motor_max_speed[1];
    if (m3_pps) *m3_pps = c->motor_max_speed[2];
}

/* ====================== 急停（系统级） ====================== */
void EmergencyStopAllMotors(void)
{
    LOG_FSM("EMERGENCY STOP! Motion halted by hardware fault");
    DroneDoorFSM_HandleEmergencyStop();
}

void EmergencyStop_Activate(void)
{
    DroneDoorFSM_HandleEmergencyStop();
}

void EmergencyStop_Release(void)
{
    FSM_Context_t* c = FSM_GetContext();
    c->emergency_stop_active = false;
    DroneDoorFSM_ClearFault();
    // 状态转换由act_clear_fault决定，可能转到IDLE或FAULT（需要手动回零）
}
