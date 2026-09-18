/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motion_alg.h
  * @brief   电机运动算法层接口定义
  *          包含梯形加减速、点位运动、回零、同步插补等运动算法
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MOTOR_ALG_H__
#define __MOTOR_ALG_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor_control.h"
#include "sensor_detect.h"
#include <stdint.h>
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* 运动状态枚举 */
typedef enum {
    ALG_STATE_IDLE = 0,
    ALG_STATE_RUNNING,
    ALG_STATE_ACCELERATING,
    ALG_STATE_DECELERATING,
    ALG_STATE_POSITIONING,
    ALG_STATE_HOME_SEARCH,
    ALG_STATE_DOOR_HOME_SEARCH,
    ALG_STATE_CALIB_HOME,        // 标定：搜索原点（任意轴标定时使用）
    ALG_STATE_CALIB_END_SEARCH,  // 标定：搜索末端限位
    ALG_STATE_CALIB_TO_ORIGIN,   // 标定：返回原点
    ALG_STATE_CALIB_TO_END,      // 标定：运动到末端位置
    ALG_STATE_ERROR
} AlgState_t;

/* 轴算法状态结构体 */
typedef struct {
    int64_t target_pulse;      // 目标脉冲位置
    int64_t current_pulse;     // 当前脉冲位置
    int64_t last_pulse;        // 上次脉冲位置
    uint32_t current_pps;       // 当前PPS速度
    uint32_t target_pps;        // 目标PPS速度
    uint16_t acceleration;     // 加速度PPS/s
    uint16_t deceleration;      // 减速度PPS/s
    uint32_t ramp_time;        // 加减速时间
    AlgState_t state;          // 运动状态
    bool direction;           // 运动方向
    bool alarm;               // 故障标志
    uint32_t ramp_start_speed;   // 加速起始速度（固定值，防止二次加速）
    uint32_t ramp_start_time;    // 加速开始时刻（用于计算已过去时间）
    uint32_t home_search_timeout; // 回零超时截止时间（ms）
    int64_t backoff_target;
    bool backoff_pending;
} AxisAlg_t;

/* 三轴运动算法结构体 */
typedef struct {
    AxisAlg_t axis[3];         // 三轴算法状态
    uint32_t home_search_target; // 回零目标位置
    int64_t sync_target[3];   // 同步运动目标位置
    bool sync_active;          // 同步运动标志
    bool sync_active_mask[3];  // 标记参与本次同步轴
} MotionAlg_t;

/* 每轴回零状态（独立表示，替代 calib_flags 的 ORIGIN_VALID 位标志）
 * RAM 状态：上电/复位后为 UNKNOWN，需回零/标定后才为 HOMED */
typedef enum {
    AXIS_HOME_UNKNOWN = 0,   /* 未回零/未知（上电、未标定） */
    AXIS_HOME_HOMING,        /* 回零中 */
    AXIS_HOME_HOMED,         /* 已回零（位置基准已建立） */
    AXIS_HOME_FAILED         /* 回零失败 */
} AxisHomeState_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* 运动算法参数（全系统统一：速度上限50000，加速度范围100~5000默认1000，默认速度3000） */
#define ALG_MIN_SPEED          200    // 最低速度 PPS
#define ALG_MAX_SPEED          50000UL // 最高速度 PPS (与MOTOR_MAX_PPS一致)
#define ALG_DEFAULT_SPEED      3000   // 默认速度 PPS
#define ALG_DEFAULT_ACCELERATION      1000  // 默认加速度 PPS/s
#define ALG_DEFAULT_DECELERATING      1000  // 默认减速度 PPS/s
#define ALG_MIN_ACCELERATION   100    // 最小加速度 PPS/s
#define ALG_MAX_ACCELERATION   5000   // 最大加速度 PPS/s
#define LEAD_MM        5U // 丝杆导程 mm
#define SUBDIV_AXIS1        2000U      // M1 实际拨码值 D5 D8 为 on， D6 D7 为 0ff
#define SUBDIV_AXIS2        2000U      // M2 实际拨码值 D5 D8 为 on， D6 D7 为 0ff
#define SUBDIV_AXIS3        2000U      // M3 实际拨码值 D5 D8 为 on， D6 D7 为 0ff

/* USER CODE END EC */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/**
 * @brief  初始化运动算法系统
 * @retval None
 */
void Alg_MotionInit(void);

/**
 * @brief  运动算法主处理函数（应在主循环中调用）
 * @retval None
 */
void Alg_MotionTask(void);

/**
 * @brief  执行绝对位置运动
 * @param  axis: 轴编号 (0-2)
 * @param  target_position: 目标位置（脉冲数）
 * @param  speed: 运动速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 * @retval None
 */
void Alg_MoveAbs(uint8_t axis, int64_t target_position, uint16_t speed, uint16_t acceleration, uint16_t deceleration);

/**
 * @brief  执行相对位置运动
 * @param  axis: 轴编号 (0-2)
 * @param  relative_position: 相对位置（脉冲数）
 * @param  speed: 运动速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 * @retval None
 */
void Alg_MoveRel(uint8_t axis, int64_t relative_position, uint16_t speed, uint16_t acceleration, uint16_t deceleration);

/**
 * @brief  启动归中电机(M1)回零搜索（固定 M1，不做轴选择）
 * @param  search_speed: 搜索速度 PPS
 * @param  fine_speed: 精确定位速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 * @param  direction: 回零方向
 * @retval None
 */
void Alg_HomeSearch(uint16_t search_speed, uint16_t fine_speed, uint16_t acceleration, uint16_t deceleration, bool direction);

/**
 * @brief  设置 M1 归中电机回零方向（与 Center_Dir 统一）
 * @param  dir 走向左限位(张开/回零方向)所需的 DIR 电平：true=DIR HIGH, false=DIR LOW
 * @note   M2/M3 门轴回零方向不受此影响（保持默认）
 * @retval None
 */
void Alg_SetM1HomeDirection(bool dir);

/**
 * @brief  启动指定轴(硬件轴号1-3)的原点搜索标定
 */
void Alg_CalibHome(uint8_t hw_axis);

/**
 * @brief  启动指定轴的末端限位标定（先回原点再搜末端）
 */
void Alg_CalibCalibrateEnd(uint8_t hw_axis);

/**
 * @brief  标定后：从原点运动到末端位置
 */
void Alg_CalibMoveToEnd(uint8_t hw_axis);

/**
 * @brief  保存指定轴当前位置为当前坐标
 */
void Alg_CalibSavePosition(uint8_t hw_axis);

/**
 * @brief  设置指定轴标定参数
 * @param  hw_axis 硬件轴号 1-3
 * @param  is_home true=原点段参数, false=末端段参数
 * @param  speed 速度 PPS
 * @param  acceleration 加速度 PPS/s
 */
/**
 * @brief  注入标定/回零路径使用的运动参数（由 drone_door_fsm 调用）
 * @param  to_origin_pps 往原点(开门位)方向速度 PPS（= 开门速度 0x0017）
 * @param  to_end_pps    往末端(夹紧位)方向速度 PPS（= 关门速度 0x0018）
 * @param  accel_pps     加减速度 PPS/s（= 0x0019）
 * @note   标定不再有独立的速度参数，直接复用业务运动速度，
 *         保证“标定时的机械行为 = 业务时的机械行为”。
 */
void Alg_SetCalibMotionParams(uint16_t to_origin_pps, uint16_t to_end_pps, uint16_t accel_pps);

/**
 * @brief  注入 M1 归中轴标定/回零的搜索速度与加速度（只影响 M1，与门轴解耦）
 * @param  pps       搜索速度 PPS（= Center_Freq_High 0x0036）
 * @param  accel_pps 搜索加速度 PPS/s（= Center_Max_Accel 0x0039）
 */
void Alg_SetM1CalibSpeed(uint16_t pps, uint16_t accel_pps);

/**
 * @brief  从 Flash 重新加载标定参数到 RAM（立即生效，无需重启）
 * @param  hw_axis 0=全部轴；1~3=指定轴
 * @note   供 param_set 直接改写 Flash 后调用：只刷新标定数据（速度/加速度/坐标/标志），
 *         不改动 home_state（回零状态）与运行位置基准
 */
void Alg_CalibReloadParams(uint8_t hw_axis);

/**
 * @brief  打印指定轴标定参数与位置
 */
void Alg_CalibPrintParams(uint8_t hw_axis);

/**
 * @brief  是否有标定流程正在进行
 */
bool Alg_CalibIsBusy(void);

/**
 * @brief  查询指定轴原点标定是否有效（用于上电回零判定）
 * @param  hw_axis 硬件轴号 1-3
 * @retval true: 原点基准已建立（home_state == AXIS_HOME_HOMED）
 */
bool Alg_CalibIsOriginValid(uint8_t hw_axis);

/**
 * @brief  查询指定轴标定的末端位置（脉冲，门夹紧位置）
 * @param  hw_axis 硬件轴号 1-3
 * @retval 标定 end_pulse；未标定/非法返回 0
 */
uint32_t Alg_CalibGetEndPulse(uint8_t hw_axis);

/**
 * @brief  查询指定轴回零状态（独立状态表示，替代标志位）
 * @param  hw_axis 硬件轴号 1-3
 * @retval 该轴回零状态（UNKNOWN/HOMING/HOMED/FAILED）
 */
AxisHomeState_t Alg_GetAxisHomeState(uint8_t hw_axis);

/**
 * @brief  门电机(M2/M3)同步运动（只作用于门轴 axis1/2，归中轴 axis0 永不参与）
 * @param  targets: 三轴目标位置数组 [axis0(忽略), axis1, axis2]
 * @param  speed: 运动速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 * @retval None
 */
void Alg_SyncMove(int64_t targets[3], uint16_t speed, uint16_t acceleration, uint16_t deceleration);

/**
 * @brief  停止所有运动
 * @param  emergency: 是否紧急停止
 * @retval None
 */
void Alg_StopAll(bool emergency);

/**
 * @brief  获取运动算法状态
 * @param  axis: 轴编号 (0-2)
 * @retval 运动状态结构体指针
 */
AxisAlg_t* Alg_GetAxisStatus(uint8_t axis);

/**
 * @brief 毫米转脉冲（区分不同轴细分）
 * @param hw_axis 硬件轴号 1/2/3
 * @param mm_val 毫米数值
 * @retval 对应脉冲数 int64_t
 */
int64_t Alg_MmToPulse(uint8_t hw_axis, uint32_t mm_val);

/**
 * @brief 脉冲转毫米（区分不同轴细分）
 * @param hw_axis 硬件轴号 1/2/3
 * @param pulse_val 脉冲数
 * @retval 对应毫米数值 uint32_t
 */
uint32_t Alg_PulseToMm(uint8_t hw_axis, int64_t pulse_val);

/* 获取轴当前脉冲位置（单位：脉冲数） */
int64_t Alg_GetCurrentPulse(uint8_t axis);

/* 获取轴当前实时速度（单位：PPS） */
uint32_t Alg_GetCurrentSpeed(uint8_t axis);

/* 设置轴当前脉冲位置（供 center_fsm 等外部驱动方同步显示用） */
void Alg_SetAxisPosition(uint8_t axis, int64_t pulse);

/* 设置轴当前实时速度（供 center_fsm 等外部驱动方同步显示用） */
void Alg_SetAxisSpeed(uint8_t axis, uint32_t pps);

/* 获取轴当前运动状态（枚举值） */
AlgState_t Alg_GetState(uint8_t axis);

/* 获取轴当前运动方向 */
bool Alg_GetDirection(uint8_t axis);

/* 获取轴当前运动位置 */
void Alg_UpdatePosition(uint8_t axis, bool direction);

/**
 * @brief  设置轴最大速度限制
 * @retval None
 */
void Alg_SetAxisMaxSpeed(uint8_t axis, uint32_t max_pps);

/**
 * @brief 强制完成门电机同步运动（由传感器触发提前结束；归中轴 axis0 忽略）
 * @param axis_mask 位掩码，bit1=轴1(门), bit2=轴2(门)，bit0 忽略
 * @param target_pulses 三个轴的目标位置（用于修正 current_pulse）
 * @param correct_position true=修正 current_pulse 为目标值，false=保持当前值
 * @retval None
 */
void Alg_ForceCompleteSync(uint8_t axis_mask, int64_t target_pulses[3], bool correct_position);


/**
 * @brief 舱门(M2/M3)归位：往开门方向搜索开门到位传感器，触发后停并设坐标为 home_pos_pulse
 * @param door 舱门号 (1=左M2, 2=右M3)
 * @param home_pos_pulse 归位完成后设置的脉冲坐标（开门目标位置对应的脉冲值）
 * @param search_speed 搜索速度 PPS
 * @param fine_speed 精定位速度 PPS（保留接口）
 * @param acceleration 加速度 PPS/s
 * @param deceleration 减速度 PPS/s
 */
void Alg_DoorHomeSearch(uint8_t door, int64_t home_pos_pulse, uint16_t search_speed, uint16_t fine_speed,
                        uint16_t acceleration, uint16_t deceleration);
                        
/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_ALG_H__ */