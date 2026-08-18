#ifndef __DRONE_DOOR_FSM_H
#define __DRONE_DOOR_FSM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "motor_control.h"
#include "motion_alg.h"
#include "sensor_detect.h"
#include "can_comm.h"
#include "key.h"

/* ====================== 硬件电机编号宏 ====================== */
#define AXIS_HOME_MOTOR         1U    // M1：归中丝杠电机
#define AXIS_DOOR_LEFT_MOTOR    2U    // M2：左舱门电机
#define AXIS_DOOR_RIGHT_MOTOR   3U    // M3：右舱门电机

/* ====================== 运动行程参数宏(mm) ====================== */
#define DOOR_OPEN_POS_MM        10U
#define DOOR_CLOSE_POS_MM       0U

/* ====================== 运动控制参数宏 ====================== */
#define HOME_STAGE_WAIT_MS      1000U  // 归中两段动作间隔1s非阻塞延时
#define DOOR_MOVE_SPEED_MM_S    4000U
#define HOME_MOVE_SPEED_MM_S    2000U
#define DOOR_ACCEL_DEFAULT      500U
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

/* ====================== 系统状态枚举 ====================== */
typedef enum {
    SYS_STATE_IDLE = 0,           // 闲时状态
    SYS_STATE_DOOR_OPEN,         // 开舱状态
    SYS_STATE_HOME_RETURN,       // 归中状态
    SYS_STATE_DOOR_CLOSE,        // 关舱状态
    SYS_STATE_FAULT,             // 故障状态
    SYS_STATE_DEBUG              // 单电机手动调试状态
} SystemState_t;

/* ====================== 状态转换原因枚举 ====================== */
typedef enum {
    TRANS_REASON_NONE = 0,        // 无触发原因
    TRANS_REASON_CMD,            // CAN/串口指令触发
    TRANS_REASON_SENSOR,         // 限位/碰撞传感器触发
    TRANS_REASON_FAULT,          // 故障自动跳转
    TRANS_REASON_E_STOP,         // 急停触发
    TRANS_REASON_COMPLETE,       // 运动任务完成
    TRANS_REASON_DEBUG,          // 进入手动调试模式
    TRANS_REASON_KEY_LOCAL       // 本地按键触发
} TransitionReason_t;

/* ====================== 归中模式枚举 ====================== */
typedef enum {
    HOME_MODE_NORMAL = 0,        // 自动业务归中
    HOME_MODE_MANUAL             // 手动调试归中
} HomeMode_t;

/* ====================== 门控制模式枚举 ====================== */
typedef enum {
    DOOR_MODE_NORMAL = 0,        // 正常自动开关舱
    DOOR_MODE_EMERGENCY          // 紧急手动开关舱
} DoorMode_t;

/* ====================== 无人机舱内状态枚举 ====================== */
typedef enum {
    DRONE_NONE = 0,              // 舱内无无人机
    DRONE_PRESENT,               // 无人机停留在舱内
    DRONE_DEPARTING,             // 无人机正在离舱起飞
    DRONE_RETURNING              // 无人机降落返航
} DroneStatus_t;

/* ====================== 整机业务流程枚举 ====================== */
typedef enum {
    FLOW_TYPE_NONE = 0,        // 无业务流程，空闲待机
    FLOW_TYPE_LANDING,         // 降落流程：开舱→上位归中指令→归中往返→等待归中确认→关舱
    FLOW_TYPE_TAKEOFF          // 起飞流程：开舱→等待上位飞机出舱指令→关舱
} FlowType_t;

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
/* ====================== 状态机全局上下文结构体 ====================== */
typedef struct {
    // 基础状态流转信息
    SystemState_t current_state;     // 当前运行状态
    SystemState_t previous_state;     // 上一状态
    TransitionReason_t trans_reason; // 本次状态切换触发原因
    uint32_t state_enter_time;       // 进入当前状态时间戳ms
    uint32_t state_timeout;          // 当前状态超时阈值ms
    uint32_t wdg_tick;               // 软件看门狗计时

    // 业务流程控制
    FlowType_t flow_type;            // 当前起降业务流程
    bool wait_home_ack;              // 归中完成上位确认等待锁
    bool wait_takeoff_ack;           // 起飞出舱关舱指令等待锁

    // 归中机构M1参数
    HomeMode_t home_mode;
    int64_t m1_hw_pos;               // M1归中轴实时硬件脉冲坐标

    // 双舱门M2/M3对称运动参数
    DoorMode_t door_mode;
    uint32_t door_target_pos;
    int64_t m2_hw_pos;               // M2左舱门实时脉冲
    int64_t m3_hw_pos;               // M3右舱门实时脉冲
    bool door_opened;
    bool door_closed;
    bool home_centering_failed;   // 归中失败标志（右限位触发）
    uint16_t home_target_mm;
    uint16_t door_open_pos_mm;    // 开门到位位置 (mm)

    // 用户可配置运动参数（由UI设置，Save写入，EEPROM持久化）
    uint16_t user_door_open_speed_pps;    // 开门速度 (PPS)
    uint16_t user_door_close_speed_pps;   // 关门速度 (PPS)
    uint16_t user_door_accel_pps_s;       // 加减速度 (PPS/s)
    uint16_t center_push_speed_pps;       // 归中推出速度 (PPS)
    uint16_t home_search_speed_pps;       // 归中回零速度 (PPS)
    uint8_t center_direction;             // 归中推出方向 (0=反向推出, 1=正向推出)
    uint16_t motor_max_speed[3];          // 各轴最大速度限制 (PPS)

    // 无人机舱内状态
    DroneStatus_t drone_status;

    // 故障信息
    uint16_t fault_code;
    uint32_t fault_occur_tick;
    bool fault_cleared;

    // 单电机调试参数
    uint8_t debug_motor;
    uint16_t debug_speed;
    uint32_t debug_distance;
    uint16_t debug_acceleration;

    // 全局运动与安全标志
    bool is_moving;                 // 任意电机正在运动总标志
    bool collision_detected;        // 碰撞传感器触发标志
    bool emergency_stop_active;     // 急停激活标志
    bool local_key_debug_trig;      // 本地按键进入调试触发标记
} FSM_Context_t;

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