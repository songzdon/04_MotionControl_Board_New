/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fsm_core.c
  * @brief   状态机核心层实现：转移表、事件分发、周期调度、安全轮询
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "fsm_core.h"
#include "fsm_states.h"
#include "motion_alg.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "log_system.h"
#include "ui/ui_popup.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN 0 */

/* 故障码（与 CAN_FAULT 对齐，保持协议不变） */
#define FSM_FAULT_NONE          0x0000U
#define FSM_FAULT_COLLISION     CAN_FAULT_DOOR1   /* 碰撞（沿用门故障码） */
#define FSM_FAULT_MOTOR_ALARM   0x0015U           /* 电机报警 */
#define FSM_FAULT_E_STOP        0x0010U           /* 急停 */
#define FSM_FAULT_TIMEOUT       0x0011U           /* 超时 */

/* USER CODE END 0 */

/* Private variables ---------------------------------------------------------*/
static FSM_Context_t s_fsm = {0};
static bool s_initialized = false;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
static void FSM_ChangeStateInternal(SystemState_t new_state);
static void FSM_CheckSafety(void);
static void FSM_RefreshAxisPos(void);

/* ===================== 转移动作（fsm_core 内简单动作） ===================== */
static void act_open_landing(FsmEventParam_t p)   { (void)p; s_fsm.flow_type = FLOW_TYPE_LANDING; }
static void act_open_takeoff(FsmEventParam_t p)   { (void)p; s_fsm.flow_type = FLOW_TYPE_TAKEOFF; }
static void act_open_complete(FsmEventParam_t p)
{
    (void)p;
    CAN_Comm_ReportDoorSensor(1, DOOR_SENSOR_OPEN);
    CAN_Comm_ReportDoorSensor(2, DOOR_SENSOR_OPEN);
    Log_MotionComplete(2, "Position Reached", s_fsm.m2_hw_pos);
    Log_MotionComplete(3, "Position Reached", s_fsm.m3_hw_pos);
}
static void act_center_complete(FsmEventParam_t p) { (void)p; Log_MotionComplete(1, "Position Reached", s_fsm.m1_hw_pos); }
static void act_close_complete(FsmEventParam_t p)
{
    (void)p;
    CAN_Comm_ReportDoorSensor(1, DOOR_SENSOR_CLOSED);
    CAN_Comm_ReportDoorSensor(2, DOOR_SENSOR_CLOSED);
    Log_MotionComplete(2, "Position Reached", 0);
    Log_MotionComplete(3, "Position Reached", 0);
}
/* 条件转移：DOOR_OPEN_WAIT 中收到归中指令（仅 LANDING 生效） */
static void act_home_cmd(FsmEventParam_t p)
{
    (void)p;
    if (s_fsm.flow_type == FLOW_TYPE_LANDING) {
        FSM_ChangeStateInternal(SYS_STATE_HOME_CENTERING);
    }
}
/* FAULT 态手动回零恢复：清除故障残留并进入 HOME_CENTERING（三轴依次回零） */
static void act_fault_home(FsmEventParam_t p)
{
    (void)p;
    s_fsm.fault_code = FSM_FAULT_NONE;
    s_fsm.fault_cleared = true;
    s_fsm.emergency_stop_active = false;
    s_fsm.flow_type = FLOW_TYPE_NONE;
    LOG_FSM("Manual homing from FAULT, starting home sequence");
    FSM_ChangeStateInternal(SYS_STATE_HOME_CENTERING);
}
/* 条件转移：DOOR_OPEN_WAIT 中收到起飞确认（仅 TAKEOFF 生效） */
static void act_takeoff_ack(FsmEventParam_t p)
{
    (void)p;
    if (s_fsm.flow_type == FLOW_TYPE_TAKEOFF) {
        FSM_ChangeStateInternal(SYS_STATE_DOOR_CLOSING);
    }
}
/* 归中失败重试 */
static void act_retry_center(FsmEventParam_t p)   { (void)p; Log_FSM_Event("HOME_FAILED_WAIT", "Retry", "Home centering retry"); }
/* 故障统一入口：设置故障码并进入 FAULT */
static void act_enter_fault(uint16_t code)
{
    s_fsm.fault_code = code;
    s_fsm.fault_occur_tick = HAL_GetTick();
    s_fsm.fault_cleared = false;
    Log_FaultTrigger(code, "FSM Safety", "Entering fault state");
    FSM_ChangeStateInternal(SYS_STATE_FAULT);
}
static void act_collision(FsmEventParam_t p)      { (void)p; act_enter_fault(FSM_FAULT_COLLISION); }
static void act_motor_alarm(FsmEventParam_t p)    { (void)p; act_enter_fault(FSM_FAULT_MOTOR_ALARM); }
static void act_estop(FsmEventParam_t p)
{
    (void)p;
    s_fsm.emergency_stop_active = true;
    act_enter_fault(FSM_FAULT_E_STOP);
}
static void act_clear_fault(FsmEventParam_t p)
{
    (void)p;
    s_fsm.fault_code = FSM_FAULT_NONE;
    s_fsm.fault_cleared = true;
    s_fsm.emergency_stop_active = false;
    /* 急停释放：若三轴原点基准已建立（执行过 calib_home 标定，持久化），
     * 位置未丢失，直接回 IDLE 无需回零；否则需手动回零建立基准 */
    if (Alg_CalibIsOriginValid(1) && Alg_CalibIsOriginValid(2) && Alg_CalibIsOriginValid(3)) {
        FSM_ChangeState(SYS_STATE_IDLE);
    } else {
        LOG_FSM("System requires manual homing. Please send home command.");
        UI_Popup_Show(POPUP_TYPE_MANUAL_HOMING);
        /* 保持 FAULT 状态：fault_code 已清零，由 FSM_Fault_Process 接管后续恢复 */
    }
}
static void act_estop_release(FsmEventParam_t p)
{
    (void)p;
    if (s_fsm.fault_code == FSM_FAULT_E_STOP) {
        act_clear_fault(p);
    }
}
static void act_stop(FsmEventParam_t p)           { (void)p; Alg_StopAll(false); }
static void act_timeout_fault(FsmEventParam_t p)  { (void)p; act_enter_fault(FSM_FAULT_TIMEOUT); }

/* ===================== 状态处理器表 ===================== */
static const FsmStateHandler_t s_handlers[SYS_STATE_COUNT] = {
    { FSM_Idle_Enter,           FSM_Idle_Exit,           FSM_Idle_Process           },
    { FSM_Homing_Enter,         FSM_Homing_Exit,         FSM_Homing_Process         },
    { FSM_DoorOpening_Enter,    FSM_DoorOpening_Exit,    FSM_DoorOpening_Process    },
    { FSM_DoorOpenWait_Enter,   FSM_DoorOpenWait_Exit,   FSM_DoorOpenWait_Process   },
    { FSM_HomeCentering_Enter,  FSM_HomeCentering_Exit,  FSM_HomeCentering_Process  },
    { FSM_HomeAckWait_Enter,    FSM_HomeAckWait_Exit,    FSM_HomeAckWait_Process    },
    { FSM_HomeFailedWait_Enter, FSM_HomeFailedWait_Exit, FSM_HomeFailedWait_Process },
    { FSM_DoorClosing_Enter,    FSM_DoorClosing_Exit,    FSM_DoorClosing_Process    },
    { FSM_Fault_Enter,          FSM_Fault_Exit,          FSM_Fault_Process          },
    { FSM_Debug_Enter,          FSM_Debug_Exit,          FSM_Debug_Process          },
};

/* ===================== 状态×事件转移表（稀疏） ===================== */
static const FsmTransition_t s_tbl_idle[] = {
    { EVT_OPEN_LANDING, SYS_STATE_DOOR_OPENING, act_open_landing },
    { EVT_OPEN_TAKEOFF, SYS_STATE_DOOR_OPENING, act_open_takeoff },
    { EVT_ENTER_DEBUG,  SYS_STATE_DEBUG,        NULL             },
};
/* 上电强制回零：三轴回零完成(Process 内完成标志) → IDLE */
static const FsmTransition_t s_tbl_homing[] = {
    { EVT_MOTION_COMPLETE, SYS_STATE_IDLE, NULL             },
    { EVT_STOP,            SYS_STATE_IDLE, act_stop         },
    { EVT_TIMEOUT,         SYS_STATE_FAULT, act_timeout_fault },
};
static const FsmTransition_t s_tbl_opening[] = {
    { EVT_CLOSE,           SYS_STATE_DOOR_CLOSING, act_stop        },
    { EVT_STOP,            SYS_STATE_IDLE,         act_stop        },
    { EVT_MOTION_COMPLETE, SYS_STATE_DOOR_OPEN_WAIT, act_open_complete },
    { EVT_TIMEOUT,         SYS_STATE_FAULT,        act_timeout_fault },
};
static const FsmTransition_t s_tbl_open_wait[] = {
    { EVT_CLOSE,      SYS_STATE_DOOR_CLOSING, act_stop      },
    { EVT_HOME_CMD,   SYS_STATE_COUNT,        act_home_cmd  },   /* 条件转移 */
    { EVT_TAKEOFF_ACK,SYS_STATE_COUNT,        act_takeoff_ack }, /* 条件转移 */
    { EVT_STOP,       SYS_STATE_IDLE,         act_stop      },
};
static const FsmTransition_t s_tbl_centering[] = {
    { EVT_CLOSE,           SYS_STATE_DOOR_CLOSING, act_stop        },
    { EVT_STOP,            SYS_STATE_IDLE,         act_stop        },
    { EVT_MOTION_COMPLETE, SYS_STATE_HOME_ACK_WAIT, act_center_complete },
    { EVT_TIMEOUT,         SYS_STATE_FAULT,        act_timeout_fault },
};
static const FsmTransition_t s_tbl_ack_wait[] = {
    { EVT_HOME_ACK, SYS_STATE_DOOR_CLOSING, act_stop },
    { EVT_CLOSE,    SYS_STATE_DOOR_CLOSING, act_stop },
    { EVT_STOP,     SYS_STATE_IDLE,         act_stop },
};
static const FsmTransition_t s_tbl_failed_wait[] = {
    { EVT_HOME_CMD, SYS_STATE_HOME_CENTERING, act_retry_center },
    { EVT_CLOSE,    SYS_STATE_DOOR_CLOSING,   act_stop         },
    { EVT_STOP,     SYS_STATE_IDLE,           act_stop         },
};
static const FsmTransition_t s_tbl_closing[] = {
    { EVT_STOP,            SYS_STATE_IDLE,         act_stop        },
    { EVT_MOTION_COMPLETE, SYS_STATE_IDLE,         act_close_complete },
    { EVT_TIMEOUT,         SYS_STATE_FAULT,        act_timeout_fault },
};
static const FsmTransition_t s_tbl_fault[] = {
    { EVT_CLEAR_FAULT,   SYS_STATE_COUNT, act_clear_fault  },   /* 动作内按回零状态决定目标 */
    { EVT_ESTOP_RELEASE, SYS_STATE_COUNT, act_estop_release },
    { EVT_HOME_CMD,      SYS_STATE_HOME_CENTERING, act_fault_home },  /* 手动回零恢复 */
};
static const FsmTransition_t s_tbl_debug[] = {
    { EVT_EXIT_DEBUG, SYS_STATE_IDLE, act_stop },
    { EVT_STOP,       SYS_STATE_IDLE, act_stop },
};

typedef struct {
    const FsmTransition_t *table;
    uint8_t count;
} FsmTransitionSet_t;

static const FsmTransitionSet_t s_transition_sets[SYS_STATE_COUNT] = {
    { s_tbl_idle,        sizeof(s_tbl_idle)/sizeof(s_tbl_idle[0])        },
    { s_tbl_homing,      sizeof(s_tbl_homing)/sizeof(s_tbl_homing[0])    },
    { s_tbl_opening,     sizeof(s_tbl_opening)/sizeof(s_tbl_opening[0])  },
    { s_tbl_open_wait,   sizeof(s_tbl_open_wait)/sizeof(s_tbl_open_wait[0]) },
    { s_tbl_centering,   sizeof(s_tbl_centering)/sizeof(s_tbl_centering[0]) },
    { s_tbl_ack_wait,    sizeof(s_tbl_ack_wait)/sizeof(s_tbl_ack_wait[0]) },
    { s_tbl_failed_wait, sizeof(s_tbl_failed_wait)/sizeof(s_tbl_failed_wait[0]) },
    { s_tbl_closing,     sizeof(s_tbl_closing)/sizeof(s_tbl_closing[0]) },
    { s_tbl_fault,       sizeof(s_tbl_fault)/sizeof(s_tbl_fault[0])      },
    { s_tbl_debug,       sizeof(s_tbl_debug)/sizeof(s_tbl_debug[0])      },
};

/* Exported functions implementation ------------------------------------------*/

FSM_Context_t* FSM_GetContext(void)
{
    return &s_fsm;
}

SystemState_t FSM_GetState(void)
{
    return s_fsm.current_state;
}

const char* FSM_StateToString(SystemState_t state)
{
    static const char* names[SYS_STATE_COUNT] = {
        "IDLE", "HOMING", "DOOR_OPENING", "DOOR_OPEN_WAIT", "HOME_CENTERING",
        "HOME_ACK_WAIT", "HOME_FAILED_WAIT", "DOOR_CLOSING", "FAULT", "DEBUG"
    };
    if (state < SYS_STATE_COUNT) return names[state];
    return "UNKNOWN";
}

/**
 * @brief 内部状态切换（动作内部使用，支持条件转移）
 */
static void FSM_ChangeStateInternal(SystemState_t new_state)
{
    if (new_state == s_fsm.current_state || new_state >= SYS_STATE_COUNT) {
        return;
    }
    /* 退出旧状态 */
    if (s_handlers[s_fsm.current_state].exit) {
        s_handlers[s_fsm.current_state].exit();
    }
    s_fsm.previous_state = s_fsm.current_state;
    s_fsm.current_state  = new_state;
    s_fsm.state_enter_time = HAL_GetTick();
    s_fsm.state_timeout    = 0;   /* 默认不限时，由 Enter 设置具体超时 */
    /* 进入新状态 */
    if (s_handlers[new_state].enter) {
        s_handlers[new_state].enter();
    }
}

/**
 * @brief 对外状态切换（供状态内部逻辑程序化转移，如归中失败）
 */
void FSM_ChangeState(SystemState_t new_state)
{
    FSM_ChangeStateInternal(new_state);
}

/**
 * @brief 初始化状态机
 */
void FSM_Init(void)
{
    if (s_initialized) return;

    memset(&s_fsm, 0, sizeof(s_fsm));
    s_fsm.current_state  = SYS_STATE_IDLE;
    s_fsm.previous_state = SYS_STATE_IDLE;
    s_fsm.state_enter_time = HAL_GetTick();
    s_fsm.flow_type      = FLOW_TYPE_NONE;
    s_fsm.fault_cleared  = true;
    s_fsm.emergency_stop_active = false;

    s_initialized = true;
    LOG_INI("FSM Core Initialized");
}

/**
 * @brief 事件分发（命令/信号统一入口）
 */
void FSM_DispatchEvent(FsmEvent_t evt, FsmEventParam_t param)
{
    /* 全局安全事件：任何非 FAULT 状态都必须响应 */
    if (s_fsm.current_state != SYS_STATE_FAULT) {
        if (evt == EVT_COLLISION)     { act_collision(param);     return; }
        if (evt == EVT_MOTOR_ALARM)   { act_motor_alarm(param);   return; }
        if (evt == EVT_ESTOP)         { act_estop(param);         return; }
    }

    /* 查当前状态转移表 */
    const FsmTransitionSet_t* set = &s_transition_sets[s_fsm.current_state];
    for (uint8_t i = 0; i < set->count; i++) {
        if (set->table[i].event != evt) continue;

        if (set->table[i].action) {
            set->table[i].action(param);
        }
        /* 若动作内部未转移且表中指定了下一状态，则执行转移 */
        if (set->table[i].next_state != SYS_STATE_COUNT &&
            s_fsm.current_state != set->table[i].next_state) {
            FSM_ChangeStateInternal(set->table[i].next_state);
        }
        return;
    }

    /* 未处理事件：忽略并记录（DEBUG 级别） */
    LOG_FSM_DBG("FSM: event %d ignored in state %s", (int)evt,
                FSM_StateToString(s_fsm.current_state));
}

/**
 * @brief 安全轮询：检测电机报警/碰撞/急停，投递对应事件
 */
static void FSM_CheckSafety(void)
{
    if (s_fsm.current_state == SYS_STATE_FAULT) {
        return;   /* 故障态由 FSM_Fault_Process 处理复位 */
    }

    /* 急停（由 EStop_Process / HandleEmergencyStop 置位） */
    if (s_fsm.emergency_stop_active) {
        FSM_DispatchEvent(EVT_ESTOP, (FsmEventParam_t){0});
        return;
    }

    /* 电机报警 */
    for (uint8_t m = 1; m <= 3; m++) {
        if (SensorDetect_IsMotorAlarm(m)) {
            FSM_DispatchEvent(EVT_MOTOR_ALARM, (FsmEventParam_t){.u8 = m});
            return;
        }
    }

    // /* 碰撞（门到位/夹紧传感器误触发视为碰撞） */
    // if (SensorDetect_IsDoorOpen(1) || SensorDetect_IsDoorOpen(2) ||
    //     SensorDetect_IsDoorClamped(1) || SensorDetect_IsDoorClamped(2)) {
    //     FSM_DispatchEvent(EVT_COLLISION, (FsmEventParam_t){0});
    // }
}

/**
 * @brief 刷新三轴硬件脉冲坐标到上下文
 */
static void FSM_RefreshAxisPos(void)
{
    AxisAlg_t* a1 = Alg_GetAxisStatus(0);
    AxisAlg_t* a2 = Alg_GetAxisStatus(1);
    AxisAlg_t* a3 = Alg_GetAxisStatus(2);
    if (a1) s_fsm.m1_hw_pos = a1->current_pulse;
    if (a2) s_fsm.m2_hw_pos = a2->current_pulse;
    if (a3) s_fsm.m3_hw_pos = a3->current_pulse;
}

/**
 * @brief 状态机周期调度（10ms）
 */
void FSM_Process(void)
{
    uint32_t now = HAL_GetTick();

    /* 安全轮询（碰撞/报警/急停 → 事件） */
    FSM_CheckSafety();

    /* 超时检测（仅运动动作状态启用，等待状态不限时） */
    if (s_fsm.state_timeout != 0 &&
        (now - s_fsm.state_enter_time) > s_fsm.state_timeout) {
        FSM_DispatchEvent(EVT_TIMEOUT, (FsmEventParam_t){0});
        return;
    }

    /* 刷新三轴位置 */
    FSM_RefreshAxisPos();

    /* 当前状态周期处理 */
    if (s_handlers[s_fsm.current_state].process) {
        s_handlers[s_fsm.current_state].process();
    }
}
