/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fsm_states.c
  * @brief   状态机 - 各状态 Enter/Exit/Process 实现
  *
  *          设计要点：
  *          - 运动动作在 Enter 中启动，Process 只做"完成/失败检测"并投递内部事件
  *          - 状态行为由状态本身表达，不再使用 door_opened/is_moving 等标志
  *          - 超时仅运动动作状态启用（Enter 中设置 state_timeout）
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "fsm_core.h"
#include "fsm_states.h"
#include "motion_alg.h"
#include "center_fsm.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "log_system.h"
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* 硬件轴号（与 CAN 协议/上位机一致） */
#define AXIS_HOME_MOTOR       1U    /* M1：归中丝杠电机 */
#define AXIS_DOOR_LEFT_MOTOR  2U    /* M2：左舱门电机 */
#define AXIS_DOOR_RIGHT_MOTOR 3U    /* M3：右舱门电机 */

/* 运动超时 (ms)：
 * 实际超时由 FSM_CalcDoorMoveTimeout() 按「行程 ÷ 速度」自适应计算，
 * 本宏仅作为短行程/低速时的**下限值**。
 * 背景：门轴行程约 44 万脉冲（≈1.1m），3000PPS 下单程需约 148s，
 * 原先固定 60s 会必然误超时 → EVT_TIMEOUT → 进 FAULT。 */
#define FSM_MOVE_TIMEOUT_MS        60000U
/* 自适应超时余量：理论耗时 ×3/2 + 固定 10s */
#define FSM_MOVE_TIMEOUT_SLACK_MS  10000U
/* 自适应超时上限：10 分钟，防止参数异常导致永不超时 */
#define FSM_MOVE_TIMEOUT_MAX_MS    600000U

/* 硬件轴号 → 算法轴号(0-2) */
#define HW_TO_ALG(hw)         ((hw) - 1U)
/* 毫米转脉冲（hw=硬件轴号 1/2/3） */
#define MM_TO_PULSE(hw, mm)   Alg_MmToPulse((hw), (uint32_t)(mm))

/* 判断硬件轴是否运动完成 */
#define AXIS_DONE(hw)         (Alg_GetState(HW_TO_ALG(hw)) == ALG_STATE_IDLE)

/* 归中失败故障码（与 drone_door_fsm.h 中 FAULT_CODE_* 保持一致） */
#define CENTER_FAULT_TIMEOUT        0x0011U
#define CENTER_FAULT_SENSOR_ERROR   0x0012U
#define CENTER_FAULT_MOTOR_ALARM    0x0015U

/* USER CODE END 0 */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void FSM_StartDoorOpen(void);
static void FSM_StartDoorClose(void);
static void FSM_CompleteDoorMotion(uint8_t close_not_open);

/* USER CODE END PFP */

/* ===================== HOMING（上电强制回零） ===================== */
/* 当前回零到哪个轴（硬件轴号 1-3），三轴依次回零 */
static uint8_t s_homing_axis = 1;

void FSM_Homing_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    c->state_timeout = 0;   /* 由各轴标定内部超时保证，不设总超时 */
    LOG_FSM("State: %s -> HOMING (power-on home, establish baseline)",
            FSM_StateToString(c->previous_state));
    s_homing_axis = 1;
    Alg_CalibHome(1);
}
void FSM_Homing_Exit(void)
{
    LOG_FSM_DBG("HOMING exit");
}
void FSM_Homing_Process(void)
{
    /* 当前轴回零流程进行中，等待 */
    if (Alg_CalibIsBusy()) return;

    /* 当前轴回零结束：校验原点基准是否建立 */
    if (!Alg_CalibIsOriginValid(s_homing_axis)) {
        LOG_FSM("HOMING: axis %d home FAILED", s_homing_axis);
        FSM_ChangeState(SYS_STATE_FAULT);
        return;
    }

    /* 依次回零下一轴 */
    if (s_homing_axis < 3) {
        s_homing_axis++;
        Alg_CalibHome(s_homing_axis);
        return;
    }

    /* 三轴全部回零完成，位置基准建立（各轴 home_state 已为 HOMED） */
    LOG_FSM("HOMING: all axes homed, baseline established");
    FSM_DispatchEvent(EVT_MOTION_COMPLETE, (FsmEventParam_t){0});
}

/* ===================== IDLE ===================== */
void FSM_Idle_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    LOG_FSM("State: %s -> IDLE",
            FSM_StateToString(c->previous_state));
    c->flow_type = FLOW_TYPE_NONE;
    c->flow_demo_mode = false;   /* 流程演示模式在回到 IDLE 时复位 */
}
void FSM_Idle_Exit(void)
{
    LOG_FSM_DBG("IDLE exit");
}
void FSM_Idle_Process(void)
{
    /* 空闲无动作 */
}

/* ===================== 门运动超时（自适应） ===================== */
/**
 * @brief  按实际行程与运行速度自适应计算门运动状态超时
 * @param  targets 三轴目标脉冲数组（下标 = 算法轴号）
 * @param  speed   本次运动速度 (PPS)
 * @retval 超时时间 (ms)
 * @note   行程取两门轴「当前运行位置 → 目标」距离的较大者（保守估计）；
 *         超时 = 理论耗时 × 1.5 + 10s 固定余量，钳位到 [下限, 上限]。
 *         自适应后改速度/改行程都不需要再调整超时常量，
 *         同时避免超时设得过大导致真出故障时迟迟不报错。
 */
static uint32_t FSM_CalcDoorMoveTimeout(const int64_t targets[3], uint16_t speed)
{
    if (speed < ALG_MIN_SPEED) speed = (uint16_t)ALG_MIN_SPEED;

    uint64_t max_dist = 0;
    for (uint8_t hw = AXIS_DOOR_LEFT_MOTOR; hw <= AXIS_DOOR_RIGHT_MOTOR; hw++) {
        uint8_t alg = HW_TO_ALG(hw);
        int64_t d = targets[alg] - Alg_GetCurrentPulse(alg);
        if (d < 0) d = -d;
        if ((uint64_t)d > max_dist) max_dist = (uint64_t)d;
    }
    if (max_dist > 0xFFFFFFFFULL) max_dist = 0xFFFFFFFFULL;

    /* 理论耗时(ms) = 距离 / 速度 × 1000；用 64 位中间量避免溢出 */
    uint64_t ms = max_dist * 1000ULL / speed;
    ms = ms * 3ULL / 2ULL + FSM_MOVE_TIMEOUT_SLACK_MS;

    if (ms < FSM_MOVE_TIMEOUT_MS)     ms = FSM_MOVE_TIMEOUT_MS;
    if (ms > FSM_MOVE_TIMEOUT_MAX_MS) ms = FSM_MOVE_TIMEOUT_MAX_MS;

    LOG_FSM("Door move: dist=%lu pulses @ %u PPS -> timeout %lu ms",
            (unsigned long)max_dist, (unsigned)speed, (unsigned long)ms);
    return (uint32_t)ms;
}

/* ===================== DOOR_OPENING ===================== */
static void FSM_StartDoorOpen(void)
{
    FSM_Context_t* c = FSM_GetContext();
    int64_t targets[3] = {0};
    /* 开门目标 = 门开到位位置（标定原点 home=0）；门从夹紧(end_pulse)反向回到 0 */
    targets[HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)]  = 0;
    targets[HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)] = 0;
    /* 超时按本次实际行程与速度自适应 */
    c->state_timeout = FSM_CalcDoorMoveTimeout(targets, c->user_door_open_speed_pps);
    Alg_SyncMove(targets, c->user_door_open_speed_pps,
                 c->user_door_accel_pps_s, c->user_door_accel_pps_s);
    Log_MotionStart(AXIS_DOOR_LEFT_MOTOR, "OPEN", c->user_door_open_speed_pps, targets[HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)]);
    Log_MotionStart(AXIS_DOOR_RIGHT_MOTOR, "OPEN", c->user_door_open_speed_pps, targets[HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)]);
}

void FSM_DoorOpening_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    LOG_FSM("State: %s -> DOOR_OPENING, flow=%s",
            FSM_StateToString(c->previous_state),
            (c->flow_type == FLOW_TYPE_LANDING) ? "LANDING" :
            (c->flow_type == FLOW_TYPE_TAKEOFF) ? "TAKEOFF" : "UNKNOWN");
    FSM_StartDoorOpen();   /* 内部按实际行程计算 state_timeout */
}
void FSM_DoorOpening_Exit(void)
{
    Alg_StopAll(false);
    LOG_FSM_DBG("DOOR_OPENING exit (stop motors)");
}
void FSM_DoorOpening_Process(void)
{
    /* 完成判定：位置到位或门到位传感器触发（任一扇） */
    bool pos_done    = AXIS_DONE(AXIS_DOOR_LEFT_MOTOR) && AXIS_DONE(AXIS_DOOR_RIGHT_MOTOR);
    bool sensor_done = SensorDetect_IsDoorOpen(1) || SensorDetect_IsDoorOpen(2);
    if (pos_done || sensor_done) {
        FSM_CompleteDoorMotion(0);
        FSM_DispatchEvent(EVT_MOTION_COMPLETE, (FsmEventParam_t){0});
    }
}

/* ===================== DOOR_OPEN_WAIT ===================== */
void FSM_DoorOpenWait_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    c->state_timeout = 0;   /* 等待状态不限时，由上位机主导 */
    LOG_FSM("State: %s -> DOOR_OPEN_WAIT, flow=%s",
            FSM_StateToString(c->previous_state),
            (c->flow_type == FLOW_TYPE_LANDING) ? "LANDING (wait home cmd)" :
            (c->flow_type == FLOW_TYPE_TAKEOFF) ? "TAKEOFF (wait ack)" : "UNKNOWN");
}
void FSM_DoorOpenWait_Exit(void)
{
    LOG_FSM_DBG("DOOR_OPEN_WAIT exit");
}
void FSM_DoorOpenWait_Process(void)
{
    /* 纯等待，无周期动作 */
}

/* ===================== HOME_CENTERING ===================== */
void FSM_HomeCentering_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    /* 归中不限状态机超时：完成/失败由 center_fsm 内部状态驱动（OPENING 120s、阶段超时、
     * 空载、右限位兜底）。OPENING 回张开位可能超 60s（M1 从远端 3000PPS×120s≈900mm），
     * 用 FSM_MOVE_TIMEOUT_MS(60s) 会过早超时误杀。 */
    c->state_timeout = 0;
    LOG_FSM("State: %s -> HOME_CENTERING",
            FSM_StateToString(c->previous_state));
    /* 原点门禁：未回零拒绝归中 */
    if (!CenterFSM_IsHomeValid()) {
        LOG_FSM("HOME_CENTERING: M1 not homed, waiting for retry");
        FSM_ChangeState(SYS_STATE_HOME_FAILED_WAIT);
        return;
    }
    /* 归中行程（mm）仅作安全上限软限位；流程演示模式（flow_demo）用虚拟传感器归中，不设软限位 */
    if (c->flow_demo_mode) {
        CenterFSM_SetSoftLimitPulses(0);
    } else {
        CenterFSM_SetSoftLimitPulses((uint32_t)MM_TO_PULSE(AXIS_HOME_MOTOR, c->home_target_mm));
    }
    if (!CenterFSM_Start(c->flow_demo_mode)) {
        LOG_FSM("HOME_CENTERING: start failed, waiting for retry");
        FSM_ChangeState(SYS_STATE_HOME_FAILED_WAIT);
        return;
    }
}
void FSM_HomeCentering_Exit(void)
{
    Alg_StopAll(false);
    CenterFSM_Stop();
    LOG_FSM_DBG("HOME_CENTERING exit (stop motors)");
}
void FSM_HomeCentering_Process(void)
{
    FSM_Context_t* c = FSM_GetContext();
    switch (CenterFSM_GetState())
    {
        case CENTER_STATE_DONE:
            LOG_FSM("HOME_CENTERING: center DONE");
            FSM_DispatchEvent(EVT_MOTION_COMPLETE, (FsmEventParam_t){0});
            break;
        case CENTER_STATE_FAILED:
        {
            CenterErr_t err = CenterFSM_GetError();
            if (err == CENTER_ERR_RIGHT_LIMIT) {
                /* 右限位：归中失败（非故障），等待上位机重试 */
                LOG_FSM("HOME_CENTERING: M1 right limit hit, waiting for retry");
                FSM_ChangeState(SYS_STATE_HOME_FAILED_WAIT);
            } else {
                /* 空载/超时/报警：置故障码，可复位重试 */
                uint16_t code = CENTER_FAULT_SENSOR_ERROR;
                if (err == CENTER_ERR_TIMEOUT)      code = CENTER_FAULT_TIMEOUT;
                else if (err == CENTER_ERR_ALARM)   code = CENTER_FAULT_MOTOR_ALARM;
                c->fault_code = code;
                LOG_FSM("HOME_CENTERING: failed (err=%d), fault=0x%04X", (int)err, code);
                FSM_ChangeState(SYS_STATE_FAULT);
            }
            break;
        }
        default:
            break;
    }
}

/* ===================== HOME_ACK_WAIT ===================== */
void FSM_HomeAckWait_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    c->state_timeout = 0;   /* 等待上位机 home_ack，不限时 */
    LOG_FSM("State: %s -> HOME_ACK_WAIT (wait home_ack)",
            FSM_StateToString(c->previous_state));
}
void FSM_HomeAckWait_Exit(void)
{
    LOG_FSM_DBG("HOME_ACK_WAIT exit");
}
void FSM_HomeAckWait_Process(void)
{
    /* 纯等待 */
}

/* ===================== HOME_FAILED_WAIT ===================== */
void FSM_HomeFailedWait_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    c->state_timeout = 0;   /* 等待上位机处理，不限时 */
    LOG_FSM("State: %s -> HOME_FAILED_WAIT (wait host retry)",
            FSM_StateToString(c->previous_state));
}
void FSM_HomeFailedWait_Exit(void)
{
    LOG_FSM_DBG("HOME_FAILED_WAIT exit");
}
void FSM_HomeFailedWait_Process(void)
{
    /* 纯等待（重试由 EVT_HOME_CMD，关舱由 EVT_CLOSE） */
}

/* ===================== DOOR_CLOSING ===================== */
static void FSM_StartDoorClose(void)
{
    FSM_Context_t* c = FSM_GetContext();
    int64_t targets[3] = {0};
    /* 关门目标 = 标定末端（门夹紧位置 end_pulse）；未标定退化为 0（靠夹紧传感器/位置到位） */
    targets[HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)]  = Alg_CalibGetEndPulse(AXIS_DOOR_LEFT_MOTOR);
    targets[HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)] = Alg_CalibGetEndPulse(AXIS_DOOR_RIGHT_MOTOR);
    /* 超时按本次实际行程与速度自适应 */
    c->state_timeout = FSM_CalcDoorMoveTimeout(targets, c->user_door_close_speed_pps);
    Alg_SyncMove(targets, c->user_door_close_speed_pps,
                 c->user_door_accel_pps_s, c->user_door_accel_pps_s);
    Log_MotionStart(AXIS_DOOR_LEFT_MOTOR, "CLOSE", c->user_door_close_speed_pps, targets[HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)]);
    Log_MotionStart(AXIS_DOOR_RIGHT_MOTOR, "CLOSE", c->user_door_close_speed_pps, targets[HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)]);
}

void FSM_DoorClosing_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    LOG_FSM("State: %s -> DOOR_CLOSING",
            FSM_StateToString(c->previous_state));
    FSM_StartDoorClose();   /* 内部按实际行程计算 state_timeout */
}
void FSM_DoorClosing_Exit(void)
{
    Alg_StopAll(false);
    LOG_FSM_DBG("DOOR_CLOSING exit (stop motors)");
}
void FSM_DoorClosing_Process(void)
{
    bool pos_done    = AXIS_DONE(AXIS_DOOR_LEFT_MOTOR) && AXIS_DONE(AXIS_DOOR_RIGHT_MOTOR);
    bool sensor_done = SensorDetect_IsDoorClamped(1) || SensorDetect_IsDoorClamped(2);
    if (pos_done || sensor_done) {
        FSM_CompleteDoorMotion(1);
        FSM_DispatchEvent(EVT_MOTION_COMPLETE, (FsmEventParam_t){0});
    }
}

/* ===================== FAULT ===================== */
void FSM_Fault_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    LOG_FSM("State: %s -> FAULT, code=0x%04X",
            FSM_StateToString(c->previous_state), c->fault_code);
    Log_FaultTrigger(c->fault_code, "State Transition", "Entered fault state");
    Alg_StopAll(true);                     /* 停机保持使能锁轴 */
    if (c->fault_code != 0) {
        CAN_Comm_ReportFault((uint8_t)c->fault_code);
    }
}
void FSM_Fault_Exit(void)
{
    LOG_FSM_DBG("FAULT exit");
}
void FSM_Fault_Process(void)
{
    FSM_Context_t* c = FSM_GetContext();
    /* 防御：故障码已清（如急停释放路径）。三轴已建基准则回 IDLE，
     * 否则提示用户需要手动回零（仅提示一次，避免每个周期刷屏） */
    if (c->fault_code == 0) {
        static bool manual_homing_hint_shown = false;
        bool all_homed = Alg_CalibIsOriginValid(1) && Alg_CalibIsOriginValid(2) && Alg_CalibIsOriginValid(3);
        if (all_homed) {
            manual_homing_hint_shown = false;   /* 复位标志，下次故障可再次提示 */
            FSM_ChangeState(SYS_STATE_IDLE);
        } else if (!manual_homing_hint_shown) {
            manual_homing_hint_shown = true;
            LOG_FSM("FAULT: System requires manual homing. Please send home command.");
        }
    }
}

/* ===================== DEBUG ===================== */
void FSM_Debug_Enter(void)
{
    FSM_Context_t* c = FSM_GetContext();
    c->state_timeout = 0;
    LOG_FSM("State: %s -> DEBUG (manual)",
            FSM_StateToString(c->previous_state));
}
void FSM_Debug_Exit(void)
{
    Alg_StopAll(true);
    LOG_FSM_DBG("DEBUG exit (stop motors)");
}
void FSM_Debug_Process(void)
{
    FSM_Context_t* c = FSM_GetContext();
    /* 调试运动完成检测 */
    if (c->debug_motor >= 1 && c->debug_motor <= 3 && AXIS_DONE(c->debug_motor)) {
        /* 运动已完成（动作由旁路命令发起） */
    }
}

/* ===================== 门运动完成公共处理 ===================== */
/**
 * @brief 门同步运动完成：强制修正位置 + 传感器上报
 * @param close_not_open 1=关舱完成, 0=开舱完成
 */
static void FSM_CompleteDoorMotion(uint8_t close_not_open)
{
    uint8_t axis_mask = (1U << HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)) |
                        (1U << HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR));
    int64_t targets[3] = {0};
    if (close_not_open) {
        targets[HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)]  = Alg_CalibGetEndPulse(AXIS_DOOR_LEFT_MOTOR);
        targets[HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)] = Alg_CalibGetEndPulse(AXIS_DOOR_RIGHT_MOTOR);
    } else {
        targets[HW_TO_ALG(AXIS_DOOR_LEFT_MOTOR)]  = 0;   /* 开门到位 = 标定原点(门开到位) */
        targets[HW_TO_ALG(AXIS_DOOR_RIGHT_MOTOR)] = 0;
    }
    /* 传感器触发时以目标位置修正坐标 */
    bool sensor_done = close_not_open
                     ? (SensorDetect_IsDoorClamped(1) || SensorDetect_IsDoorClamped(2))
                     : (SensorDetect_IsDoorOpen(1)    || SensorDetect_IsDoorOpen(2));
    Alg_ForceCompleteSync(axis_mask, targets, sensor_done);
}
