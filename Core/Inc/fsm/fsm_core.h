/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    fsm_core.h
  * @brief   无人机起降舱门控制系统 - 状态机核心层
  *          事件驱动状态机：状态/事件枚举、上下文、转移表、事件分发
  *
  *          设计说明（事件驱动 + 稀疏转移表）：
  *          - 命令(主动发起)与事件(异步反馈)严格分离，事件统一走 FSM_DispatchEvent
  *          - 每个状态有独立的 Enter/Exit/Process 处理器 + 状态×事件转移表
  *          - 无第三方依赖，纯 C99，可移植
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef FSM_CORE_H
#define FSM_CORE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/**
 * @brief 系统状态枚举（顶层状态）
 * @note  与旧实现不同：原先用布尔标志(door_opened/wait_ack/is_moving...)表达的
 *        子阶段，现在全部提升为独立状态，状态即行为。
 */
typedef enum {
    SYS_STATE_IDLE = 0,            /* 空闲待机 */
    SYS_STATE_HOMING,              /* 上电强制回零（建立位置基准） */
    SYS_STATE_DOOR_OPENING,        /* 开舱动作（双门同步运动） */
    SYS_STATE_DOOR_OPEN_WAIT,      /* 舱已开，等待上位机（landing等home指令 / takeoff等起飞ack） */
    SYS_STATE_HOME_CENTERING,      /* 归中动作（M1往返） */
    SYS_STATE_HOME_ACK_WAIT,       /* 归中完成，等待上位机 home_ack */
    SYS_STATE_HOME_FAILED_WAIT,    /* 归中失败（右限位触发），等待上位机重试/关舱 */
    SYS_STATE_DOOR_CLOSING,        /* 关舱动作（双门同步运动） */
    SYS_STATE_FAULT,               /* 故障 */
    SYS_STATE_DEBUG,               /* 单电机手动调试 */
    SYS_STATE_COUNT                /* 状态数量（哨兵） */
} SystemState_t;

/**
 * @brief 状态机事件枚举
 * @note  业务命令(open/close/center/stop/debug)和外部异步信号(home_ack/
 *        takeoff_ack/传感器/超时)统一用事件表达，由 FSM_DispatchEvent 投递。
 */
typedef enum {
    EVT_NONE = 0,

    /* ---- 业务命令事件 ---- */
    EVT_OPEN_LANDING,              /* open landing：开舱(降落流程) */
    EVT_OPEN_TAKEOFF,              /* open takeoff：开舱(起飞流程) */
    EVT_CLOSE,                     /* close：关舱 */
    EVT_CENTER,                    /* center：归中推出，param.u16=行程mm */
    EVT_STOP,                      /* stop：停止所有运动 */
    EVT_CLEAR_FAULT,               /* clear_fault：清除故障 */
    EVT_ENTER_DEBUG,               /* debug：进入调试模式 */
    EVT_EXIT_DEBUG,                /* exit_debug：退出调试模式 */

    /* ---- 外部异步信号事件 ---- */
    EVT_HOME_CMD,                  /* 上位机归中指令（CAN home / 串口） */
    EVT_HOME_ACK,                  /* 上位机归中完成确认 */
    EVT_TAKEOFF_ACK,               /* 上位机起飞出舱确认 */

    /* ---- 内部生成事件 ---- */
    EVT_MOTION_COMPLETE,           /* 当前运动动作完成（状态内检测生成） */

    /* ---- 安全/故障事件 ---- */
    EVT_COLLISION,                 /* 碰撞传感器触发 */
    EVT_MOTOR_ALARM,               /* 电机报警 */
    EVT_ESTOP,                     /* 急停触发 */
    EVT_ESTOP_RELEASE,             /* 急停释放 */

    /* ---- 系统事件 ---- */
    EVT_TIMEOUT,                   /* 状态超时（仅运动动作状态启用） */

    EVT_COUNT                      /* 事件数量（哨兵） */
} FsmEvent_t;

/**
 * @brief 事件参数联合体
 * @note  center 用 u16 传行程mm；故障事件用 u16 传故障码；其余为 0
 */
typedef union {
    uint32_t u32;
    int32_t  i32;
    uint16_t u16;
    uint8_t  u8;
} FsmEventParam_t;

/**
 * @brief 业务流程类型（用于 DOOR_OPEN_WAIT 区分等待目标）
 */
typedef enum {
    FLOW_TYPE_NONE = 0,            /* 无业务流程 */
    FLOW_TYPE_LANDING,             /* 降落：开舱→归中→home_ack→关舱 */
    FLOW_TYPE_TAKEOFF              /* 起飞：开舱→takeoff_ack→关舱 */
} FlowType_t;

/**
 * @brief 状态机上下文（保留业务参数；状态相关布尔标志全部消除）
 */
typedef struct {
    /* ---- 基础流转 ---- */
    SystemState_t current_state;
    SystemState_t previous_state;
    uint32_t      state_enter_time;   /* 进入当前状态时刻 ms */
    uint32_t      state_timeout;      /* 当前状态超时阈值 ms（0=不限时） */
    /* 每轴回零状态由 motion_alg 的 AxisHomeState_t 独立表示，此处不再保留 homed 标志 */

    /* ---- 业务流程 ---- */
    FlowType_t    flow_type;          /* 当前起降流程 */
    bool          flow_demo_mode;     /* 流程演示模式：归中用虚拟传感器(Demo_*)，便于无FSR/光电时演示 */

    /* ---- 归中机构 M1 ---- */
    int64_t       m1_hw_pos;          /* M1 实时脉冲坐标 */

    /* ---- 双舱门 M2/M3 ---- */
    int64_t       m2_hw_pos;
    int64_t       m3_hw_pos;
    uint16_t      home_target_mm;     /* 归中行程 (mm) */
    uint16_t      door_open_pos_mm;   /* 开门到位位置 (mm) */

    /* ---- 用户可配置运动参数 ---- */
    uint16_t      user_door_open_speed_pps;
    uint16_t      user_door_close_speed_pps;
    uint16_t      user_door_accel_pps_s;
    uint16_t      center_push_speed_pps;
    uint16_t      home_search_speed_pps;
    uint8_t       center_direction;   /* 0=反向推出, 1=正向推出 */
    uint16_t      motor_max_speed[3];

    /* ---- 无人机舱内状态 ---- */
    uint8_t       drone_status;

    /* ---- 故障信息 ---- */
    uint16_t      fault_code;
    uint32_t      fault_occur_tick;
    bool          fault_cleared;
    bool          emergency_stop_active;

    /* ---- 单电机调试参数 ---- */
    uint8_t       debug_motor;
    uint16_t      debug_speed;
    uint32_t      debug_distance;
    uint16_t      debug_acceleration;
} FSM_Context_t;

/* 转移表动作函数原型 */
typedef void (*FsmAction_t)(FsmEventParam_t param);

/**
 * @brief 单条转移：某状态下收到 event → 执行 action → 进入 next_state
 * @note  next_state == SYS_STATE_COUNT 表示"不转移，仅执行动作"
 */
typedef struct {
    FsmEvent_t     event;
    SystemState_t  next_state;
    FsmAction_t    action;
} FsmTransition_t;

/**
 * @brief 状态处理器：Enter/Exit/Process
 * @note  Process 为周期处理函数（10ms），负责状态内动作与内部事件生成
 */
typedef struct {
    void (*enter)(void);
    void (*exit)(void);
    void (*process)(void);
} FsmStateHandler_t;

/* USER CODE END ET */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/**
 * @brief 初始化状态机（含业务参数加载）
 */
void FSM_Init(void);

/**
 * @brief 状态机周期调度（10ms），处理超时与状态内逻辑
 */
void FSM_Process(void);

/**
 * @brief 事件分发（命令/信号统一入口）
 * @param evt   事件
 * @param param 事件参数（无参传 {0}）
 */
void FSM_DispatchEvent(FsmEvent_t evt, FsmEventParam_t param);

/**
 * @brief 获取当前状态
 */
SystemState_t FSM_GetState(void);

/**
 * @brief 状态枚举转字符串
 */
const char* FSM_StateToString(SystemState_t state);

/**
 * @brief 获取状态机上下文（供门面/上层读取业务参数）
 */
FSM_Context_t* FSM_GetContext(void);

/**
 * @brief 程序化状态切换（供状态内部逻辑使用，如归中失败检测）
 * @param new_state 目标状态
 */
void FSM_ChangeState(SystemState_t new_state);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* FSM_CORE_H */
