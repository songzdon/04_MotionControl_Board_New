/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motion_alg.c
  * @brief   电机运动算法层实现
  *          包含梯形加减速、点位运动、回零、同步插补等运动算法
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
#include "motion_alg.h"
#include "param_storage.h"
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* 运动算法全局状态 */
static MotionAlg_t motionAlg = {0};

/* 用户代码段 - 私有变量 */
// static uint32_t motion_alg_timer = 0;
// static uint32_t motion_alg_timer_used = 0; // 用于避免未使用警告
static uint32_t motion_alg_last_update = 0;

/* 归中速度参数（由 Alg_SetCenterSpeeds 设置） */
static uint16_t center_search_pps = 3000;   // 归中回零搜索速度 (PPS)
static uint16_t center_push_pps = 3000;     // 归中推出速度 (PPS)
static bool center_push_forward = false;    // 归中推出方向：false=反向推出(默认), true=正向推出

/* 各轴最大速度限制（由 Alg_SetAxisMaxSpeed 设置，从EEPROM系统参数加载） */
static uint32_t axis_max_pps[3] = {5000, 5000, 5000};

// 脚本执行上下文（用于非阻塞动作序列）
typedef enum {
    SCRIPT_IDLE = 0,
    SCRIPT_CENTER_HOMING,    // 归中回零中
    SCRIPT_CENTER_MOVING     // 归中推出中
} ScriptState_t;

typedef struct {
    ScriptState_t state;
    uint8_t axis;
    uint16_t target_mm;
    int64_t target_pulse;
    uint32_t start_time;
} ScriptContext_t;

static ScriptContext_t g_script = {0};

/* 限位保护状态（上一周期限位电平，用于上升沿检测） */
static bool home_right_limit_failure = false;  // 归中右限位触发（归中失败）标志
static bool prev_door1_limit = false;          // 门1上一周期限位状态
static bool prev_door2_limit = false;          // 门2上一周期限位状态
static bool prev_home_right = false;           // 归中右限位上一周期状态
static bool prev_home_left = false;            // 归中左限位上一周期状态

/* ====================== 舱门(M2/M3)归位上下文 ====================== */
#define DOOR_HOME_BACKOFF_MM    5U      // 已在开门位时先回退距离 (mm)
#define DOOR_HOME_TIMEOUT_MS    30000U  // 归位搜索超时 (ms)
#define DOOR_HOME_SEARCH_PPS    3000U   // 归位搜索速度 (PPS)
#define DOOR_HOME_FINE_PPS      300U    // 归位精定位/回退速度 (PPS)

typedef enum {
    DOOR_HOME_STAGE_IDLE = 0,
    DOOR_HOME_STAGE_BACKOFF,   // 已在开门位，先回退脱离传感器
    DOOR_HOME_STAGE_SEARCH     // 往开门方向搜索
} DoorHomeStage_t;

typedef struct {
    DoorHomeStage_t stage;
    uint8_t door;               // 舱门号 1/2
    uint8_t axis;               // 算法轴号 1/2
    int64_t home_pos_pulse;     // 归位完成后设置的脉冲坐标
    uint32_t timeout_tick;      // 搜索超时截止时间 (ms)
    uint16_t fine_pps;
    uint16_t accel;
    uint16_t decel;
} DoorHomeCtx_t;

static DoorHomeCtx_t g_door_home = {0};

typedef enum {
    M1_DEBUG_IDLE = 0,
    M1_DEBUG_HOME,
    M1_DEBUG_RETURN_ORIGIN_FOR_END,
    M1_DEBUG_SEARCH_END,
    M1_DEBUG_RETURN_ORIGIN_FOR_MOVE,
    M1_DEBUG_MOVE_END
} M1DebugStage_t;

typedef struct {
    M1DebugStage_t stage;
    uint32_t home_speed;
    uint32_t home_accel;
    uint32_t end_speed;
    uint32_t end_accel;
    uint32_t origin_pulse;
    uint32_t end_pulse;
    uint32_t current_pulse;
    uint32_t calib_flags;
    uint32_t timeout_tick;
} M1DebugCtx_t;

static M1DebugCtx_t g_m1_debug = {
    .stage = M1_DEBUG_IDLE,
    .home_speed = 3000,
    .home_accel = 2000,
    .end_speed = 3000,
    .end_accel = 2000
};

#define M1_DEBUG_FLAG_ORIGIN_VALID  (1U << 0)
#define M1_DEBUG_FLAG_END_VALID     (1U << 1)
#define M1_DEBUG_FLAG_CURRENT_VALID (1U << 2)
#define M1_DEBUG_TIMEOUT_MS         300000U
#define M1_DEBUG_MIN_SPEED          1U

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* 内部函数声明 */
static void Alg_ProcessRamp(uint8_t axis);
static void Alg_CalculateRampTime(uint8_t axis);
static bool Alg_AxisIsMoving(uint8_t axis);
static void Alg_StopAxis(uint8_t axis);
static void Alg_LimitProtect(void);
static void Alg_ProcessDoorHome(void);
static void Alg_ProcessM1Debug(void);
static void Alg_M1DebugStartMove(bool direction, uint32_t speed, uint32_t accel);
static void Alg_M1DebugStartPositionMove(int64_t target, uint32_t speed, uint32_t accel);
static void Alg_M1DebugFinish(bool success);
static void Alg_M1DebugProcessRamp(void);
static void Alg_M1DebugCalculateRampTime(void);

/* USER CODE END PFP */

/* Exported functions implementation ------------------------------------------*/
/**
 * @brief  初始化运动算法系统
 */
void Alg_MotionInit(void)
{
    // 初始化所有轴算法状态
    for(uint8_t i = 0; i < 3; i++)
    {
        motionAlg.axis[i].current_pulse = 0;
        motionAlg.axis[i].target_pulse = 0;
        motionAlg.axis[i].last_pulse = 0;
        motionAlg.axis[i].current_pps = 0;
        motionAlg.axis[i].target_pps = 0;
        motionAlg.axis[i].acceleration = ALG_DEFAULT_ACCELERATION;
        motionAlg.axis[i].deceleration = ALG_DEFAULT_DECELERATING;
        motionAlg.axis[i].ramp_time = 0;
        motionAlg.axis[i].state = ALG_STATE_IDLE;
        motionAlg.axis[i].direction = true;
        motionAlg.axis[i].alarm = false;
        motionAlg.sync_active_mask[i] = false;
    }

    uint32_t value;
    if (ParamStorage_Read(PARAM_ID_M1_HOME_SPEED, &value, sizeof(value)) == STORAGE_OK && value >= 100 && value <= 5000)
        g_m1_debug.home_speed = value;
    if (ParamStorage_Read(PARAM_ID_M1_HOME_ACCEL, &value, sizeof(value)) == STORAGE_OK && value >= 100 && value <= 5000)
        g_m1_debug.home_accel = value;
    if (ParamStorage_Read(PARAM_ID_M1_END_SPEED, &value, sizeof(value)) == STORAGE_OK && value >= 100 && value <= 5000)
        g_m1_debug.end_speed = value;
    if (ParamStorage_Read(PARAM_ID_M1_END_ACCEL, &value, sizeof(value)) == STORAGE_OK && value >= 100 && value <= 5000)
        g_m1_debug.end_accel = value;
    if (ParamStorage_Read(PARAM_ID_M1_ORIGIN_PULSE, &value, sizeof(value)) == STORAGE_OK)
        g_m1_debug.origin_pulse = value;
    if (ParamStorage_Read(PARAM_ID_M1_END_PULSE, &value, sizeof(value)) == STORAGE_OK)
        g_m1_debug.end_pulse = value;
    if (ParamStorage_Read(PARAM_ID_M1_CURRENT_PULSE, &value, sizeof(value)) == STORAGE_OK)
    {
        g_m1_debug.current_pulse = value;
        motionAlg.axis[0].current_pulse = (int64_t)value;
    }
    if (ParamStorage_Read(PARAM_ID_M1_CALIB_FLAGS, &value, sizeof(value)) == STORAGE_OK)
        g_m1_debug.calib_flags = value;
    
    motionAlg.home_search_target = 0;
    motionAlg.sync_active = false;
    memset(motionAlg.sync_target, 0, sizeof(motionAlg.sync_target));
    motion_alg_last_update = HAL_GetTick();
    printf("Motion Algorithm System Initialized\r\n");
}

/**
 * @brief  判断轴是否处于运动状态
 */
static bool Alg_AxisIsMoving(uint8_t axis)
{
    AlgState_t s = motionAlg.axis[axis].state;
    return (s == ALG_STATE_RUNNING || s == ALG_STATE_ACCELERATING || s == ALG_STATE_DECELERATING);
}

/**
 * @brief  正常停止单个轴（不触发报警/急停）
 */
static void Alg_StopAxis(uint8_t axis)
{
    MC_StopPulse(axis + 1);
    motionAlg.axis[axis].state = ALG_STATE_IDLE;
    motionAlg.axis[axis].current_pps = 0;
}

/**
 * @brief  限位保护：运动过程中对应限位传感器触发 → 正常停止
 * @note   门1(M2)/门2(M3)成对启停：任一门的限位触发即停两扇；
 *         归中(M1)独立：右限位触发=归中失败，左限位（非回零态）触发=正常停止。
 *         使用上升沿检测，避免从限位处启动被误停。不触发报警/急停。
 */
static void Alg_LimitProtect(void)
{
    // ---- 门对（axis1=M2, axis2=M3）----
    bool door_moving = Alg_AxisIsMoving(1) || Alg_AxisIsMoving(2);
    bool door1_active = SensorDetect_IsDoorOpen(1) || SensorDetect_IsDoorClamped(1);
    bool door2_active = SensorDetect_IsDoorOpen(2) || SensorDetect_IsDoorClamped(2);
    bool door1_edge = door1_active && !prev_door1_limit;
    bool door2_edge = door2_active && !prev_door2_limit;
    prev_door1_limit = door1_active;
    prev_door2_limit = door2_active;
    if (door_moving && (door1_edge || door2_edge))
    {
        Alg_StopAxis(1);
        Alg_StopAxis(2);
        printf("Limit: door limit hit, stop M2/M3 (normal stop)\r\n");
    }

    // ---- 归中（axis0=M1）----
    bool m1_moving = (g_m1_debug.stage == M1_DEBUG_IDLE) &&
                     (Alg_AxisIsMoving(0) || (motionAlg.axis[0].state == ALG_STATE_HOME_SEARCH));
    bool home_right = SensorDetect_IsHomeRightLimit();
    bool home_left  = SensorDetect_IsHomeFound();
    bool home_right_edge = home_right && !prev_home_right;
    bool home_left_edge  = home_left  && !prev_home_left;
    prev_home_right = home_right;
    prev_home_left  = home_left;
    if (m1_moving && home_right_edge)
    {
        Alg_StopAxis(0);
        home_right_limit_failure = true;
        printf("Limit: M1 right limit hit, home centering FAILED (normal stop)\r\n");
    }
    else if (m1_moving && home_left_edge && motionAlg.axis[0].state != ALG_STATE_HOME_SEARCH
             && g_script.state != SCRIPT_CENTER_MOVING)  // 推出阶段远离左限位，左限位触发视为干扰/残留，忽略
    {
        Alg_StopAxis(0);
        printf("Limit: M1 left limit hit (normal stop)\r\n");
    }
}

/**
 * @brief  运动算法主处理函数
 */
void Alg_MotionTask(void)
{
    uint32_t current_time = HAL_GetTick();
    
    // 控制周期10ms
    if(current_time - motion_alg_last_update >= 10)
    {
        motion_alg_last_update = current_time;
        
        for(uint8_t i = 0; i < 3; i++)
        {
            AxisAlg_t* axis = &motionAlg.axis[i];
            
            // 检查故障状态
            axis->alarm = SensorDetect_IsMotorAlarm(i + 1);
            
            if(axis->alarm)
            {
                // 报警中：仅首次触发时停止并打印（保持 ERROR 状态避免反复触发刷屏）
                if(axis->state != ALG_STATE_ERROR)
                {
                    axis->state = ALG_STATE_ERROR;
                    printf("Axis %d ALARM! Stopping motion.\r\n", i + 1);
                    // 算法层停止运动（驱动器常使能，由硬件锁轴）
                    Alg_StopAll(true);
                }
            }
            else
            {
                // 报警已消失：将 ERROR 状态恢复为 IDLE，使轴可再次使用
                if(axis->state == ALG_STATE_ERROR)
                {
                    axis->state = ALG_STATE_IDLE;
                    printf("Axis %d alarm cleared, recovered\r\n", i + 1);
                }
            }
            
            // 如果当前处于匀速（RUNNING）状态，检查是否需要开始减速
            if (axis->state == ALG_STATE_RUNNING) 
            {
                int64_t remain = axis->target_pulse - axis->current_pulse;
                if (remain < 0) remain = -remain;

                // 计算当前速度下需要的刹车脉冲数（匀减速）
                // 动态余量 = 当前速度 × 2，确保高速时也有足够刹车距离
                uint32_t brake_pulses = (axis->current_pps * axis->current_pps) / (2 * axis->deceleration)
                                       + (axis->current_pps * 2);

                // 如果剩余距离 <= 刹车距离，且尚未开始减速，则强制转入减速状态
                if (remain > 0 && remain <= brake_pulses) 
                {
                    // 设置减速目标：最终速度为 0
                    axis->target_pps = 0;
                    axis->ramp_start_speed = axis->current_pps;
                    axis->ramp_start_time = HAL_GetTick();
                    // 减速时间 = 起始速度 / 减速度（单位：毫秒）
                    axis->ramp_time = (axis->ramp_start_speed * 1000) / axis->deceleration;
                    // 切换状态为减速
                    axis->state = ALG_STATE_DECELERATING;
                }
            }

            // 处理运动状态
            if(axis->state == ALG_STATE_RUNNING || axis->state == ALG_STATE_ACCELERATING || axis->state == ALG_STATE_DECELERATING)
            {
                Alg_ProcessRamp(i);
            }
            
            // 处理回零搜索状态
            if(axis->state == ALG_STATE_HOME_SEARCH)
            {
                // 检查原点传感器
                bool home_sensor = SensorDetect_IsHomeFound();
                if(home_sensor)
                {
                    // 找到原点，停止运动
                    Alg_StopAxis(i);
                    axis->current_pulse = 0; // 设置当前位置为0
                    printf("Axis %d home position found at position 0\r\n", i + 1);
                }
                else if(current_time > axis->home_search_timeout)
                {
                    Alg_StopAxis(i);
                    axis->state = ALG_STATE_ERROR;   // 标记为错误
                    printf("Axis %d home search TIMEOUT!\n", i + 1);
                }
            }
            
            // 更新上次处理时间
            axis->last_pulse = axis->current_pulse;
        }

        // M1 专用标定/往返流程优先处理限位，避免被普通归中逻辑抢先终止
        Alg_ProcessM1Debug();

        // ===== 限位保护：运动过程中对应限位传感器触发 → 正常停止（非报警/急停） =====
        Alg_LimitProtect();

        // 处理同步运动
        if(motionAlg.sync_active)
        {
            bool all_reached = true;
            for(uint8_t i = 1; i < 3; i++)
            {
                if (!motionAlg.sync_active_mask[i]) continue;
                int64_t diff = motionAlg.sync_target[i] - motionAlg.axis[i].current_pulse;
                if(diff < 0) diff = -diff;
                // 允许1脉冲误差，避免丢脉冲卡死
                if(diff > 1)
                {
                    all_reached = false;
                    break;
                }
            }
            
            if(all_reached)
            {
                // 所有门轴到达目标位置，停止同步运动
                for(uint8_t i = 1; i < 3; i++)
                {
                    if (motionAlg.sync_target[i] != 0)
                    {
                        Alg_StopAxis(i);
                    }
                }
                motionAlg.sync_active = false;
                printf("Sync move completed\r\n");
            }
        }

        // 处理归中脚本（回零→推出到目标位置）
        if (g_script.state == SCRIPT_CENTER_HOMING)
        {
            uint8_t axis = g_script.axis;
            if (motionAlg.axis[axis].state == ALG_STATE_IDLE)
            {
                if (home_right_limit_failure)
                {
                    // 回零期间碰到右限位 → 归中失败
                    g_script.state = SCRIPT_IDLE;
                    printf("Center script: FAILED, M1 right limit hit during homing\r\n");
                }
                else
                {
                    // 回零完成，开始推出到目标位置
                    g_script.state = SCRIPT_CENTER_MOVING;
                    g_script.target_pulse = Alg_MmToPulse(axis + 1, g_script.target_mm);
                    printf("Center script: homing done, moving to %ld pulses (target=%dmm)\r\n",
                           (long)g_script.target_pulse, g_script.target_mm);

                    // 推出方向由 center_push_forward 决定：
                    //   false=反向推出（默认，回零撞左限位后回推到中心）
                    //   true =正向推出（与回零搜索同向推出）
                    int64_t target = g_script.target_pulse;
                    if (!center_push_forward) target = -target;
                    if (target != 0)
                    {
                        Alg_MoveAbs(axis, target, center_push_pps, 2000, 2000);
                    }
                    else
                    {
                        printf("Center script: target is zero, skip move\r\n");
                        g_script.state = SCRIPT_IDLE;
                    }
                }
            }
            else if (motionAlg.axis[axis].state == ALG_STATE_ERROR)
            {
                printf("Center script: axis %d error during homing!\r\n", axis + 1);
                g_script.state = SCRIPT_IDLE;
            }
        }
        else if (g_script.state == SCRIPT_CENTER_MOVING)
        {
            uint8_t axis = g_script.axis;
            if (motionAlg.axis[axis].state == ALG_STATE_IDLE)
            {
                g_script.state = SCRIPT_IDLE;
                if (home_right_limit_failure)
                    printf("Center script: FAILED, M1 right limit hit during move\r\n");
                else
                    printf("Center script: move to %dmm completed\r\n", g_script.target_mm);
            }
            else if (motionAlg.axis[axis].state == ALG_STATE_ERROR)
            {
                printf("Center script: axis %d error during move!\r\n", axis + 1);
                g_script.state = SCRIPT_IDLE;
            }
        }

        // 处理舱门归位脚本（M2/M3 单独归位）
        Alg_ProcessDoorHome();
    }
}

/**
 * @brief  执行绝对位置运动
 * @param  axis: 轴编号 (0-2)
 * @param  target_position: 目标位置（脉冲数）
 * @param  speed: 运动速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 */
void Alg_MoveAbs(uint8_t axis, int64_t target_position, uint16_t speed, uint16_t acceleration, uint16_t deceleration)
{
    if(axis > 2) return;
    
    AxisAlg_t* axis_alg = &motionAlg.axis[axis];
    
    // 检查电机是否处于故障状态
    if(axis_alg->alarm)
    {
        printf("Axis %d in alarm state! Clear alarm first.\r\n", axis + 1);
        return;
    }
    
    // 设置运动参数（速度限制到该轴最大速度）
    if (speed > axis_max_pps[axis]) speed = (uint16_t)axis_max_pps[axis];
    axis_alg->target_pulse = target_position;
    axis_alg->current_pps = ALG_MIN_SPEED;
    axis_alg->target_pps = speed;
    axis_alg->acceleration = acceleration;
    axis_alg->deceleration = deceleration;
    axis_alg->direction = (target_position > axis_alg->current_pulse) ? true : false;
    
    // 计算加减速时间
    Alg_CalculateRampTime(axis);
    
    // 启动电机
    MC_StartPulse(axis + 1, axis_alg->direction, axis_alg->current_pps);
    
    printf("Axis %d absolute move to %ld pulses, speed %d PPS\r\n", axis + 1, (int32_t)target_position, speed);
}

/**
 * @brief  执行相对位置运动
 * @param  axis: 轴编号 (0-2)
 * @param  relative_position: 相对位置（脉冲数）
 * @param  speed: 运动速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 */
void Alg_MoveRel(uint8_t axis, int64_t relative_position, uint16_t speed, uint16_t acceleration, uint16_t deceleration)
{
    if(axis > 2) return;
    
    AxisAlg_t* axis_alg = &motionAlg.axis[axis];
    
    // 计算目标位置
    int64_t target_position = axis_alg->current_pulse + relative_position;
    
    // 调用绝对位置运动
    Alg_MoveAbs(axis, target_position, speed, acceleration, deceleration);
}

/**
 * @brief  启动回零搜索
 * @param  axis: 轴编号 (0-2)
 * @param  search_speed: 搜索速度 PPS
 * @param  fine_speed: 精确定位速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 */
void Alg_HomeSearch(uint16_t search_speed, uint16_t fine_speed, uint16_t acceleration, uint16_t deceleration, bool direction)
{
    const uint8_t axis = 0;  // 归中电机固定 M1(axis0)，不做轴选择
    
    AxisAlg_t* axis_alg = &motionAlg.axis[axis];
    
    // 检查电机是否处于故障状态
    if(axis_alg->alarm)
    {
        printf("Axis %d in alarm state! Clear alarm first.\r\n", axis + 1);
        return;
    }
    
    if (axis_alg->state != ALG_STATE_IDLE && axis_alg->state != ALG_STATE_ERROR)
    {
        printf("Axis %d busy, cannot home\r\n", axis + 1);
        return;
    }

    if (SensorDetect_IsHomeFound()) 
    {
        printf("Axis %d already at home, backing off first\r\n", axis + 1);

        // 回退 5mm（负方向）。直接整数计算脉冲，避免 Alg_MmToPulse 的 uint32_t 参数
        // 接收负数变成大正数（原实现 Alg_MmToPulse(axis, -5) 是错误用法，且 axis 非硬件轴号）。
        // M1 硬件轴号=1：pulse = 5mm * SUBDIV_AXIS1 / LEAD_MM = 5 * 2000 / 5 = 2000 脉冲
        int64_t backoff_pulse = -((int64_t)5 * SUBDIV_AXIS1 / LEAD_MM);
        Alg_MoveRel(axis, backoff_pulse, 200, 100, 100); // 使用低速微动
        axis_alg->backoff_pending = true;
        axis_alg->state = ALG_STATE_HOME_SEARCH;  // 保持回零状态
        printf("Axis %d backoff started, moving %ld pulses\r\n", axis + 1, (long)backoff_pulse);
        return;
    }

    // 设置回零参数（速度限制到该轴最大速度）
    if (search_speed > axis_max_pps[axis]) search_speed = (uint16_t)axis_max_pps[axis];
    axis_alg->current_pps = search_speed;
    axis_alg->target_pps = fine_speed;
    axis_alg->acceleration = acceleration;
    axis_alg->deceleration = deceleration;
    axis_alg->direction = direction; // 假设回零方向为正向
    
    // 更新状态
    axis_alg->home_search_timeout = HAL_GetTick() + 20000;  
    axis_alg->state = ALG_STATE_HOME_SEARCH;
    
    // 启动电机
    MC_StartPulse(axis + 1, axis_alg->direction, axis_alg->current_pps);
    
    printf("Axis %d home search started, search speed %d PPS\r\n", axis + 1, search_speed);
}

static void Alg_M1DebugStartMove(bool direction, uint32_t speed, uint32_t accel)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    int64_t search_target = direction ? INT64_MAX / 4 : INT64_MIN / 4;

    if (speed > axis_max_pps[0]) speed = axis_max_pps[0];

    axis->target_pulse = search_target;
    axis->current_pps = M1_DEBUG_MIN_SPEED;
    axis->target_pps = speed;
    axis->acceleration = accel;
    axis->deceleration = accel;
    axis->direction = direction;
    Alg_M1DebugCalculateRampTime();
    MC_StartPulse(1, direction, M1_DEBUG_MIN_SPEED);
    g_m1_debug.timeout_tick = HAL_GetTick() + M1_DEBUG_TIMEOUT_MS;
}

static void Alg_M1DebugCalculateRampTime(void)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    uint32_t speed_diff = (axis->target_pps > axis->current_pps)
                        ? axis->target_pps - axis->current_pps
                        : axis->current_pps - axis->target_pps;
    uint32_t accel = axis->acceleration;

    if (accel == 0) accel = ALG_MIN_ACCELERATION;
    axis->ramp_time = (uint32_t)(((uint64_t)speed_diff * 1000ULL) / accel);
    if (axis->ramp_time < 20U) axis->ramp_time = 20U;
    axis->ramp_start_speed = axis->current_pps;
    axis->ramp_start_time = HAL_GetTick();
    axis->state = (axis->target_pps > axis->current_pps)
                ? ALG_STATE_ACCELERATING : ALG_STATE_DECELERATING;
}

static void Alg_M1DebugStartPositionMove(int64_t target, uint32_t speed, uint32_t accel)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    if (speed > axis_max_pps[0]) speed = axis_max_pps[0];
    axis->target_pulse = target;
    axis->current_pps = M1_DEBUG_MIN_SPEED;
    axis->target_pps = speed;
    axis->acceleration = accel;
    axis->deceleration = accel;
    axis->direction = target > axis->current_pulse;
    Alg_M1DebugCalculateRampTime();
    MC_StartPulse(1, axis->direction, M1_DEBUG_MIN_SPEED);
    g_m1_debug.timeout_tick = HAL_GetTick() + M1_DEBUG_TIMEOUT_MS;
}

static void Alg_M1DebugSaveCalibration(void)
{
    uint32_t origin = g_m1_debug.origin_pulse;
    uint32_t end = g_m1_debug.end_pulse;
    uint32_t current = g_m1_debug.current_pulse;
    uint32_t flags = g_m1_debug.calib_flags;
    ParamStorage_Write(PARAM_ID_M1_ORIGIN_PULSE, &origin, sizeof(origin));
    ParamStorage_Write(PARAM_ID_M1_END_PULSE, &end, sizeof(end));
    ParamStorage_Write(PARAM_ID_M1_CURRENT_PULSE, &current, sizeof(current));
    ParamStorage_Write(PARAM_ID_M1_CALIB_FLAGS, &flags, sizeof(flags));
}

static void Alg_M1DebugFinish(bool success)
{
    Alg_StopAxis(0);
    if (!success) {
        motionAlg.axis[0].state = ALG_STATE_ERROR;
        g_m1_debug.stage = M1_DEBUG_IDLE;
        printf("M1 debug operation failed\r\n");
        return;
    }
    g_m1_debug.stage = M1_DEBUG_IDLE;
}

static void Alg_ProcessM1Debug(void)
{
    if (g_m1_debug.stage == M1_DEBUG_IDLE) return;

    AxisAlg_t *axis = &motionAlg.axis[0];
    uint32_t now = HAL_GetTick();

    if (axis->state == ALG_STATE_IDLE && SensorDetect_IsHomeFound()) {
        axis->current_pulse = 0;
        g_m1_debug.current_pulse = 0;
        g_m1_debug.origin_pulse = 0;
        g_m1_debug.calib_flags |= M1_DEBUG_FLAG_ORIGIN_VALID | M1_DEBUG_FLAG_CURRENT_VALID;
        Alg_M1DebugSaveCalibration();
        if (g_m1_debug.stage == M1_DEBUG_RETURN_ORIGIN_FOR_END) {
            g_m1_debug.stage = M1_DEBUG_SEARCH_END;
            Alg_M1DebugStartMove(true, g_m1_debug.end_speed, g_m1_debug.end_accel);
            axis->state = ALG_STATE_M1_DEBUG_END_SEARCH;
            printf("M1 origin confirmed, end search started\r\n");
        } else if (g_m1_debug.stage == M1_DEBUG_RETURN_ORIGIN_FOR_MOVE) {
            g_m1_debug.stage = M1_DEBUG_MOVE_END;
            Alg_M1DebugStartPositionMove((int64_t)g_m1_debug.end_pulse,
                                         g_m1_debug.end_speed, g_m1_debug.end_accel);
            axis->state = ALG_STATE_M1_DEBUG_TO_END;
            printf("M1 origin confirmed, move to end started\r\n");
        }
        return;
    }

    if (axis->alarm || now > g_m1_debug.timeout_tick) {
        Alg_M1DebugFinish(false);
        return;
    }

    if (axis->state == ALG_STATE_M1_DEBUG_HOME ||
        axis->state == ALG_STATE_M1_DEBUG_END_SEARCH)
    {
        // 搜索状态的速度变化仍由现有线性斜坡处理，限位则立即停脉冲。
        Alg_M1DebugProcessRamp();

        if (g_m1_debug.stage == M1_DEBUG_HOME && SensorDetect_IsHomeFound()) {
            Alg_StopAxis(0);
            axis->current_pulse = 0;
            g_m1_debug.origin_pulse = 0;
            g_m1_debug.current_pulse = 0;
            g_m1_debug.calib_flags |= M1_DEBUG_FLAG_ORIGIN_VALID | M1_DEBUG_FLAG_CURRENT_VALID;
            Alg_M1DebugSaveCalibration();
            g_m1_debug.stage = M1_DEBUG_IDLE;
            printf("M1 origin found, position cleared and saved\r\n");
            return;
        }

        if (g_m1_debug.stage == M1_DEBUG_SEARCH_END && SensorDetect_IsHomeRightLimit()) {
            Alg_StopAxis(0);
            if (axis->current_pulse < 0 || axis->current_pulse > UINT32_MAX) {
                Alg_M1DebugFinish(false);
                printf("M1 end pulse out of uint32 range\r\n");
                return;
            }
            g_m1_debug.end_pulse = (uint32_t)axis->current_pulse;
            g_m1_debug.current_pulse = g_m1_debug.end_pulse;
            g_m1_debug.calib_flags |= M1_DEBUG_FLAG_END_VALID | M1_DEBUG_FLAG_CURRENT_VALID;
            Alg_M1DebugSaveCalibration();
            g_m1_debug.stage = M1_DEBUG_IDLE;
            printf("M1 end found, position %lu pulses saved\r\n", (unsigned long)g_m1_debug.end_pulse);
            return;
        }
    }

    if (axis->state == ALG_STATE_M1_DEBUG_TO_ORIGIN) {
        Alg_M1DebugProcessRamp();
        if (SensorDetect_IsHomeFound()) {
            Alg_StopAxis(0);
            axis->current_pulse = 0;
            g_m1_debug.current_pulse = 0;
            g_m1_debug.calib_flags |= M1_DEBUG_FLAG_ORIGIN_VALID | M1_DEBUG_FLAG_CURRENT_VALID;
            Alg_M1DebugSaveCalibration();
            axis->state = ALG_STATE_IDLE;
            // 下一次10ms周期才启动第二段，保证先停稳、清零，再从最小速度加速。
            if (g_m1_debug.stage == M1_DEBUG_RETURN_ORIGIN_FOR_END) {
                g_m1_debug.stage = M1_DEBUG_SEARCH_END;
                Alg_M1DebugStartMove(true, g_m1_debug.end_speed, g_m1_debug.end_accel);
                axis->state = ALG_STATE_M1_DEBUG_END_SEARCH;
                printf("M1 origin confirmed, end search started\r\n");
            } else if (g_m1_debug.stage == M1_DEBUG_RETURN_ORIGIN_FOR_MOVE) {
                g_m1_debug.stage = M1_DEBUG_MOVE_END;
                Alg_M1DebugStartPositionMove((int64_t)g_m1_debug.end_pulse,
                                             g_m1_debug.end_speed, g_m1_debug.end_accel);
                axis->state = ALG_STATE_M1_DEBUG_TO_END;
                printf("M1 origin confirmed, move to end started\r\n");
            }
            return;
        }
    }

    if (axis->state == ALG_STATE_M1_DEBUG_TO_END) {
        Alg_M1DebugProcessRamp();
        if (axis->state == ALG_STATE_IDLE) {
            if (axis->current_pulse >= 0 && axis->current_pulse <= UINT32_MAX) {
                g_m1_debug.current_pulse = (uint32_t)axis->current_pulse;
                g_m1_debug.calib_flags |= M1_DEBUG_FLAG_CURRENT_VALID;
                Alg_M1DebugSaveCalibration();
                g_m1_debug.stage = M1_DEBUG_IDLE;
                printf("M1 moved to end position\r\n");
            } else {
                Alg_M1DebugFinish(false);
            }
        }
    }
}

static void Alg_M1DebugProcessRamp(void)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    AlgState_t debug_state = axis->state;

    if (axis->current_pps < axis->target_pps) {
        axis->state = ALG_STATE_ACCELERATING;
        Alg_ProcessRamp(0);
        if (axis->state == ALG_STATE_ACCELERATING || axis->state == ALG_STATE_RUNNING)
            axis->state = debug_state;
    }
}

void Alg_M1DebugHome(void)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    if (g_m1_debug.stage != M1_DEBUG_IDLE || axis->state != ALG_STATE_IDLE || axis->alarm) {
        printf("M1 home busy or alarm\r\n");
        return;
    }
    g_m1_debug.stage = M1_DEBUG_HOME;
    if (SensorDetect_IsHomeFound()) {
        Alg_StopAxis(0);
        axis->current_pulse = 0;
        g_m1_debug.origin_pulse = 0;
        g_m1_debug.current_pulse = 0;
        g_m1_debug.calib_flags |= M1_DEBUG_FLAG_ORIGIN_VALID | M1_DEBUG_FLAG_CURRENT_VALID;
        Alg_M1DebugSaveCalibration();
        g_m1_debug.stage = M1_DEBUG_IDLE;
        printf("M1 origin already active, position cleared\r\n");
        return;
    }
    Alg_M1DebugStartMove(false, g_m1_debug.home_speed, g_m1_debug.home_accel);
    axis->state = ALG_STATE_M1_DEBUG_HOME;
    printf("M1 origin search started: speed=%lu accel=%lu\r\n",
           (unsigned long)g_m1_debug.home_speed, (unsigned long)g_m1_debug.home_accel);
}

void Alg_M1DebugCalibrateEnd(void)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    if (g_m1_debug.stage != M1_DEBUG_IDLE || axis->state != ALG_STATE_IDLE || axis->alarm) {
        printf("M1 end calibration busy or alarm\r\n");
        return;
    }
    if (SensorDetect_IsHomeRightLimit()) {
        if (axis->current_pulse < 0 || axis->current_pulse > UINT32_MAX) {
            printf("M1 current end pulse out of uint32 range\r\n");
            return;
        }
        Alg_StopAxis(0);
        g_m1_debug.end_pulse = (uint32_t)axis->current_pulse;
        g_m1_debug.current_pulse = g_m1_debug.end_pulse;
        g_m1_debug.calib_flags |= M1_DEBUG_FLAG_END_VALID | M1_DEBUG_FLAG_CURRENT_VALID;
        Alg_M1DebugSaveCalibration();
        printf("M1 end limit already active, position %lu pulses saved\r\n",
               (unsigned long)g_m1_debug.end_pulse);
        return;
    }
    g_m1_debug.stage = M1_DEBUG_RETURN_ORIGIN_FOR_END;
    if (SensorDetect_IsHomeFound()) {
        Alg_StopAxis(0);
        axis->current_pulse = 0;
        g_m1_debug.current_pulse = 0;
        axis->state = ALG_STATE_IDLE;
        return;
    }
    Alg_M1DebugStartMove(false, g_m1_debug.home_speed, g_m1_debug.home_accel);
    axis->state = ALG_STATE_M1_DEBUG_TO_ORIGIN;
    printf("M1 end calibration: returning to origin\r\n");
}

void Alg_M1DebugMoveToEnd(void)
{
    AxisAlg_t *axis = &motionAlg.axis[0];
    if (g_m1_debug.stage != M1_DEBUG_IDLE || axis->state != ALG_STATE_IDLE || axis->alarm) {
        printf("M1 move-to-end busy or alarm\r\n");
        return;
    }
    if ((g_m1_debug.calib_flags & M1_DEBUG_FLAG_END_VALID) == 0) {
        printf("M1 end position is not calibrated\r\n");
        return;
    }
    g_m1_debug.stage = M1_DEBUG_RETURN_ORIGIN_FOR_MOVE;
    if (SensorDetect_IsHomeFound()) {
        Alg_StopAxis(0);
        axis->current_pulse = 0;
        axis->state = ALG_STATE_IDLE;
        return;
    }
    Alg_M1DebugStartMove(false, g_m1_debug.home_speed, g_m1_debug.home_accel);
    axis->state = ALG_STATE_M1_DEBUG_TO_ORIGIN;
    printf("M1 move-to-end: returning to origin\r\n");
}

void Alg_M1DebugSavePosition(void)
{
    if (g_m1_debug.stage != M1_DEBUG_IDLE || motionAlg.axis[0].state != ALG_STATE_IDLE) {
        printf("M1 is moving, cannot save position\r\n");
        return;
    }
    if (motionAlg.axis[0].current_pulse < 0) {
        printf("M1 position is negative, cannot save as uint32\r\n");
        return;
    }
    g_m1_debug.current_pulse = (uint32_t)motionAlg.axis[0].current_pulse;
    g_m1_debug.calib_flags |= M1_DEBUG_FLAG_CURRENT_VALID;
    Alg_M1DebugSaveCalibration();
    printf("M1 current position saved: %lu pulses\r\n", (unsigned long)g_m1_debug.current_pulse);
}

void Alg_M1DebugLoadPosition(void)
{
    motionAlg.axis[0].current_pulse = (int64_t)g_m1_debug.current_pulse;
}

void Alg_M1DebugSetHomeParam(uint16_t speed, uint16_t acceleration)
{
    g_m1_debug.home_speed = speed;
    g_m1_debug.home_accel = acceleration;
    uint32_t value = speed;
    ParamStorage_Write(PARAM_ID_M1_HOME_SPEED, &value, sizeof(value));
    value = acceleration;
    ParamStorage_Write(PARAM_ID_M1_HOME_ACCEL, &value, sizeof(value));
}

void Alg_M1DebugSetEndParam(uint16_t speed, uint16_t acceleration)
{
    g_m1_debug.end_speed = speed;
    g_m1_debug.end_accel = acceleration;
    uint32_t value = speed;
    ParamStorage_Write(PARAM_ID_M1_END_SPEED, &value, sizeof(value));
    value = acceleration;
    ParamStorage_Write(PARAM_ID_M1_END_ACCEL, &value, sizeof(value));
}

    void Alg_M1DebugPrintParams(void)
    {
        printf("=== M1 Saved Parameters ===\r\n");
        printf("Home: speed=%lu PPS, accel=%lu PPS/s\r\n",
            (unsigned long)g_m1_debug.home_speed,
            (unsigned long)g_m1_debug.home_accel);
        printf("End: speed=%lu PPS, accel=%lu PPS/s\r\n",
            (unsigned long)g_m1_debug.end_speed,
            (unsigned long)g_m1_debug.end_accel);
        printf("Origin: %lu pulses\r\n", (unsigned long)g_m1_debug.origin_pulse);
        printf("End position: %lu pulses\r\n", (unsigned long)g_m1_debug.end_pulse);
        printf("Current position: %lu pulses\r\n", (unsigned long)g_m1_debug.current_pulse);
        printf("Flags: 0x%08lX [origin=%s, end=%s, current=%s]\r\n",
            (unsigned long)g_m1_debug.calib_flags,
            (g_m1_debug.calib_flags & M1_DEBUG_FLAG_ORIGIN_VALID) ? "VALID" : "INVALID",
            (g_m1_debug.calib_flags & M1_DEBUG_FLAG_END_VALID) ? "VALID" : "INVALID",
            (g_m1_debug.calib_flags & M1_DEBUG_FLAG_CURRENT_VALID) ? "VALID" : "INVALID");
        printf("Runtime position: %ld pulses\r\n", (long)motionAlg.axis[0].current_pulse);
        printf("===========================\r\n");
    }

bool Alg_M1DebugIsBusy(void)
{
    return g_m1_debug.stage != M1_DEBUG_IDLE;
}

/**
 * @brief  三轴同步运动
 * @param  targets: 三轴目标位置数组 [axis0, axis1, axis2]
 * @param  speed: 运动速度 PPS
 * @param  acceleration: 加速度 PPS/s
 * @param  deceleration: 减速度 PPS/s
 */
void Alg_SyncMove(int64_t targets[3], uint16_t speed, uint16_t acceleration, uint16_t deceleration)
{
    bool all_ready = true;
    uint8_t active_axis_count = 0;

    motionAlg.sync_active = false;
    memset(motionAlg.sync_active_mask, 0, sizeof(motionAlg.sync_active_mask));
    memset(motionAlg.sync_target, 0, sizeof(motionAlg.sync_target));

    // 只处理门轴（M2/M3 = axis1/2）；归中轴(M1=axis0) 永不参与门同步
    for (uint8_t i = 1; i < 3; i++) 
    {
        if (motionAlg.axis[i].current_pulse == targets[i]) continue;  // 跳过不参与同步的门轴

        AxisAlg_t* axis_alg = &motionAlg.axis[i];
        active_axis_count++;

        // 检查故障
        if (axis_alg->alarm) {
            printf("Axis %d in alarm state! Sync aborted.\r\n", i + 1);
            all_ready = false;
            break;
        }

        // 检查是否空闲
        if (axis_alg->state != ALG_STATE_IDLE) {
            printf("Axis %d busy, cannot sync.\r\n", i + 1);
            all_ready = false;
            break;
        }

        // 设置目标位置（速度限制到该轴最大速度）
        axis_alg->target_pulse = targets[i];
        // 起始速度设为 MIN_SPEED
        axis_alg->current_pps = ALG_MIN_SPEED;
        if (speed > axis_max_pps[i]) speed = (uint16_t)axis_max_pps[i];
        axis_alg->target_pps = speed;
        axis_alg->acceleration = acceleration;
        axis_alg->deceleration = deceleration;
        axis_alg->direction = (targets[i] > axis_alg->current_pulse) ? true : false;

        // 计算加减速时间
        Alg_CalculateRampTime(i);
    }

    if (!all_ready || active_axis_count == 0) {
        printf("Sync move aborted: not ready or no target.\r\n");
        return;
    }

    // 配置同步目标
    memset(motionAlg.sync_target, 0, sizeof(motionAlg.sync_target)); // 清零所有目标
    memset(motionAlg.sync_active_mask, 0, sizeof(motionAlg.sync_active_mask)); // 清除掩码
    for (uint8_t i = 1; i < 3; i++) {
        if (motionAlg.axis[i].current_pulse != targets[i]) {
            motionAlg.sync_target[i] = targets[i];
            motionAlg.sync_active_mask[i] = true;
        }
    }
    motionAlg.sync_active = true;

    // 启动所有参与的门电机
    for (uint8_t i = 1; i < 3; i++) {
        if (motionAlg.sync_active_mask[i]) {
            MC_StartPulse(i + 1, motionAlg.axis[i].direction, motionAlg.axis[i].current_pps);
        }
    }

    printf("Sync move started: ");
    for (uint8_t i = 1; i < 3; i++) {
        if (motionAlg.sync_active_mask[i]) printf("M%d=%ld ", i+1, (long)targets[i]);
    }
    printf("speed %d PPS\r\n", speed);
}

/**
 * @brief  停止所有运动
 * @param  emergency: 是否紧急停止
 */
void Alg_StopAll(bool emergency)
{
    for(uint8_t i = 0; i < 3; i++)
    {
        MC_StopPulse(i + 1);
        if (emergency && motionAlg.axis[i].alarm)
        {
            // 急停且该轴仍在报警：保持 ERROR 状态，
            // 否则下一周期报警检测分支会因 state!=ERROR 反复触发，造成刷屏且无法恢复
            motionAlg.axis[i].state = ALG_STATE_ERROR;
        }
        else
        {
            motionAlg.axis[i].state = ALG_STATE_IDLE;
        }
        if (!emergency)
        {
            motionAlg.axis[i].alarm = false;   // 非紧急停止时清除报警
        }
    }
    motionAlg.sync_active = false;

    // 停止并重置所有进行中的脚本：否则下一个 10ms 周期脚本会误判轴已完成
    // （轴被置 IDLE），从而重新启动电机，导致"按停止却停不下来"。
    g_script.state = SCRIPT_IDLE;
    g_door_home.stage = DOOR_HOME_STAGE_IDLE;
    g_m1_debug.stage = M1_DEBUG_IDLE;
    
    printf("All motion stopped. Emergency: %s\r\n", emergency ? "YES" : "NO");
}

/**
 * @brief  查询归中右限位触发标志（归中失败）
 * @retval true: 已触发, false: 未触发
 */
bool Alg_IsHomeRightLimitHit(void)
{
    return home_right_limit_failure;
}

/**
 * @brief  清除归中右限位触发标志
 * @retval None
 */
void Alg_ClearHomeRightLimitFlag(void)
{
    home_right_limit_failure = false;
}

/**
 * @brief  获取运动算法状态
 * @param  axis: 轴编号 (0-2)
 * @retval 运动状态结构体指针
 */
AxisAlg_t* Alg_GetAxisStatus(uint8_t axis)
{
    if(axis > 2) return NULL;
    return &motionAlg.axis[axis];
}

/* Private functions implementation -----------------------------------------*/
/**
 * @brief  处理加减速曲线
 * @param  axis: 轴编号 (0-2)
 */
static void Alg_ProcessRamp(uint8_t axis)
{
    AxisAlg_t* axis_alg = &motionAlg.axis[axis];
    
    if(axis_alg->state != ALG_STATE_ACCELERATING && axis_alg->state != ALG_STATE_DECELERATING)
    {
        return;
    }
    
    uint32_t current_time = HAL_GetTick();
    uint32_t elapsed_time = current_time - axis_alg->ramp_start_time;
    
    // 检查是否完成加减速
    if(elapsed_time >= axis_alg->ramp_time)
    {
        if(axis_alg->target_pps == 0)
        {
            axis_alg->current_pps = 0;
            axis_alg->current_pulse = axis_alg->target_pulse;
            MC_StopPulse(axis + 1);   // 硬件停止
            axis_alg->state = ALG_STATE_IDLE;
            return;
        }

        // 设置目标速度
        axis_alg->current_pps = axis_alg->target_pps;
        MC_SetPPS(axis + 1, axis_alg->current_pps);
        axis_alg->state = ALG_STATE_RUNNING;
        return;
    }
    
    // 计算当前速度（线性插值）
    float progress = (float)elapsed_time / axis_alg->ramp_time;
    if (progress >= 1.0f) {
        progress = 1.0f;
    }
    int32_t current_speed = (int32_t)axis_alg->ramp_start_speed + ((int32_t)axis_alg->target_pps - (int32_t)axis_alg->ramp_start_speed) * progress;
    if (current_speed < 0) current_speed = 0;
    // 更新电机速度
    axis_alg->current_pps = (uint32_t)current_speed;
    MC_SetPPS(axis + 1, current_speed);
}

/**
 * @brief  计算加减速时间
 * @param  axis: 轴编号 (0-2)
 */
static void Alg_CalculateRampTime(uint8_t axis)
{
    
    AxisAlg_t* axis_alg = &motionAlg.axis[axis];

    printf("CalcRamp: cur=%lu, tgt=%lu\r\n", axis_alg->current_pps, axis_alg->target_pps);

    // 计算速度差
    uint32_t speed_diff = (axis_alg->target_pps > axis_alg->current_pps) ? 
                        axis_alg->target_pps - axis_alg->current_pps : 
                        axis_alg->current_pps - axis_alg->target_pps;
    
    uint32_t acc = (axis_alg->target_pps > axis_alg->current_pps)
             ? axis_alg->acceleration
             : axis_alg->deceleration;
    if (acc == 0) acc = ALG_MIN_ACCELERATION;
    uint32_t time_ms = (speed_diff * 1000) / acc;
    
    // 限制最小时间
    if(time_ms < 20) time_ms = 20;
    if(time_ms > 5000) time_ms = 5000; // 最大5秒
    
    axis_alg->ramp_time = time_ms;
    axis_alg->ramp_start_speed = axis_alg->current_pps;  // 起始速度
    axis_alg->ramp_start_time  = HAL_GetTick();
    // 设置初始状态为加速或减速
    if(axis_alg->target_pps > axis_alg->current_pps)
        axis_alg->state = ALG_STATE_ACCELERATING;
    else
        axis_alg->state = ALG_STATE_DECELERATING;
}

/**
 * @brief 毫米转脉冲
 * @param hw_axis 硬件轴号 1/2/3
 * @param mm_val 毫米数值
 * @retval 对应脉冲数 int64_t
 */
int64_t Alg_MmToPulse(uint8_t hw_axis, uint32_t mm_val)
{
    uint32_t pulse_per_rev = 10000;  // 默认值
    switch (hw_axis) {
        case 1: pulse_per_rev = SUBDIV_AXIS1; break;
        case 2: pulse_per_rev = SUBDIV_AXIS2; break;
        case 3: pulse_per_rev = SUBDIV_AXIS3; break;
        default: break;
    }

    return (int64_t)mm_val * pulse_per_rev / LEAD_MM;
}

/**
 * @brief 脉冲转毫米
 * @param hw_axis 硬件轴号 1/2/3
 * @param pulse_val 脉冲数
 * @retval 对应毫米数值 uint32_t
 */
uint32_t Alg_PulseToMm(uint8_t hw_axis, int64_t pulse_val)
{
    uint32_t pulse_per_rev = 10000;
    switch (hw_axis) {
        case 1: pulse_per_rev = SUBDIV_AXIS1; break;
        case 2: pulse_per_rev = SUBDIV_AXIS2; break;
        case 3: pulse_per_rev = SUBDIV_AXIS3; break;
        default: break;
    }
    if (pulse_per_rev == 0) return 0;
    if (pulse_val < 0) pulse_val = -pulse_val;

    return (uint32_t)(pulse_val * LEAD_MM / pulse_per_rev);
}

/**
 * @brief  获取轴当前脉冲位置
 * @param  axis: 轴编号 (0-2)
 * @retval 当前脉冲数，若轴号非法返回0
 */
int64_t Alg_GetCurrentPulse(uint8_t axis)
{
    if (axis >= 3) return 0;
    return motionAlg.axis[axis].current_pulse;
}

/**
 * @brief  获取轴当前实时速度（PPS）
 * @param  axis: 轴编号 (0-2)
 * @retval 当前速度值，若轴号非法返回0
 */
uint32_t Alg_GetCurrentSpeed(uint8_t axis)
{
    if (axis >= 3) return 0;
    return motionAlg.axis[axis].current_pps;
}

/**
 * @brief  获取轴当前运动状态
 * @param  axis: 轴编号 (0-2)
 * @retval 状态枚举值，若轴号非法返回 ALG_STATE_ERROR
 */
AlgState_t Alg_GetState(uint8_t axis)
{
    if (axis >= 3) return ALG_STATE_ERROR;
    return motionAlg.axis[axis].state;
}

bool Alg_GetDirection(uint8_t axis)
{
    if (axis >= 3) return true;
    return motionAlg.axis[axis].direction;
}

/**
 * @brief  更新算法层当前位置（由PWM中断回调调用）
 * @param  axis: 轴编号 (0-2)
 * @param  direction: 运动方向 (true=正转/脉冲增加, false=反转/脉冲减少)
 * @retval None
 */
void Alg_UpdatePosition(uint8_t axis, bool direction)
{
    if (axis >= 3) return;
    
    AxisAlg_t* p = &motionAlg.axis[axis];

    // 仅在运动状态累加位置：PWM 停止后定时器 UPDATE 中断仍持续触发，
    // 若无条件累加会导致 current_pulse 漂移/过冲（进度条涨到满、电机已停仍计数）
    if (p->state == ALG_STATE_IDLE || p->state == ALG_STATE_ERROR) return;

    if (direction) {
        p->current_pulse++;
    } else {
        p->current_pulse--;
    }
    
    // 检查是否到达目标
    if (p->state != ALG_STATE_IDLE && 
        p->state != ALG_STATE_ERROR && 
        p->state != ALG_STATE_HOME_SEARCH &&
        p->state != ALG_STATE_DOOR_HOME_SEARCH) 
    {
        // 使用有符号数计算差值，防止无符号溢出
        int64_t diff = (int64_t)p->target_pulse - (int64_t)p->current_pulse;
        if (diff < 0) diff = -diff;
        
        // 允许 2 个脉冲的计数误差
        if (diff <= 2) {
            // 停止硬件脉冲输出
            MC_StopPulse(axis + 1);
            // 修正微小偏差
            p->current_pulse = p->target_pulse;
            p->current_pps = 0;
            // 切换状态为空闲
            p->state = ALG_STATE_IDLE;
        }
    }
}

void Alg_Action_Center(uint16_t dist_mm)
{
    const uint8_t axis = 0;  // 归中电机固定 M1(axis0)，不做轴选择

    // 如果已有脚本在运行，先强制终止
    if (g_script.state != SCRIPT_IDLE) {
        printf("Script busy, stopping previous.\r\n");
        Alg_StopAll(true);
        g_script.state = SCRIPT_IDLE;
        HAL_Delay(10);
    }

    // 检查当前轴状态
    if (Alg_GetState(axis) != ALG_STATE_IDLE) {
        printf("Axis %d busy, stopping.\r\n", axis);
        Alg_StopAll(false);
        HAL_Delay(50);
    }

    // 填充上下文，启动回零
    g_script.state = SCRIPT_CENTER_HOMING;
    g_script.axis = axis;
    g_script.target_mm = dist_mm;
    g_script.start_time = HAL_GetTick();

    printf("Center script started: Homing axis %d...\r\n", axis);
    // 回零搜索：速度用 Alg_SetCenterSpeeds 配置（默认3000）/ 精定位300 PPS / 加减速2000
    Alg_HomeSearch(center_search_pps, 300, 2000, 2000, true);
}

/**
 * @brief  设置归中电机速度参数（回零搜索速度 / 推出速度）
 * @param  search_pps 回零搜索速度 PPS
 * @param  push_pps 归中推出速度 PPS
 * @retval None
 */
void Alg_SetCenterSpeeds(uint16_t search_pps, uint16_t push_pps)
{
    if (search_pps >= ALG_MIN_SPEED && search_pps <= ALG_MAX_SPEED)
        center_search_pps = search_pps;
    if (push_pps >= ALG_MIN_SPEED && push_pps <= ALG_MAX_SPEED)
        center_push_pps = push_pps;
    printf("Center speeds set: search=%d PPS, push=%d PPS\r\n",
           center_search_pps, center_push_pps);
}

/**
 * @brief  设置归中推出方向
 * @param  forward true=正向推出, false=反向推出（默认）
 * @retval None
 */
void Alg_SetCenterDirection(bool forward)
{
    center_push_forward = forward;
    printf("Center push direction set to %s\r\n", forward ? "FORWARD" : "BACKWARD");
}

/**
 * @brief  设置轴最大速度限制（从EEPROM系统参数加载）
 * @param  axis 轴编号 (0-2)
 * @param  max_pps 最大速度 PPS
 * @retval None
 */
void Alg_SetAxisMaxSpeed(uint8_t axis, uint32_t max_pps)
{
    if (axis >= 3) return;
    if (max_pps < ALG_MIN_SPEED) max_pps = ALG_MIN_SPEED;
    axis_max_pps[axis] = max_pps;
}

/**
 * @brief 强制完成同步运动（由传感器触发提前结束）
 * @param axis_mask 位掩码，bit0=轴0, bit1=轴1, bit2=轴2
 * @param target_pulses 三个轴的目标位置（用于修正 current_pulse）
 * @param correct_position true=修正 current_pulse 为目标值，false=保持当前值
 * @retval None
 */
void Alg_ForceCompleteSync(uint8_t axis_mask, int64_t target_pulses[3], bool correct_position)
{
    // 只停止门电机（忽略归中轴 axis0，M1 永不参与门动作）
    for (uint8_t i = 1; i < 3; i++) {
        if (axis_mask & (1 << i)) {
            // 停止硬件脉冲输出：传感器到位提前结束时必须停脉冲，
            // 否则硬件 PWM 仍会继续发脉冲，导致电机过冲/位置漂移
            MC_StopPulse(i + 1);
            
            // 重置轴状态
            AxisAlg_t* axis = &motionAlg.axis[i];
            axis->state = ALG_STATE_IDLE;
            axis->current_pps = 0;
            
            // 如果启用位置修正，将 current_pulse 设为理论目标值
            if (correct_position) {
                axis->current_pulse = target_pulses[i];
            }
            
            // 重置加减速临时变量
            axis->ramp_time = 0;
            axis->ramp_start_time = 0;
            axis->ramp_start_speed = 0;
        }
    }

    // 清除同步运动标志
    motionAlg.sync_active = false;
    memset(motionAlg.sync_active_mask, 0, sizeof(motionAlg.sync_active_mask));
    memset(motionAlg.sync_target, 0, sizeof(motionAlg.sync_target));

    // 3. 可选：打印调试信息
    // printf("Sync force completed by sensor, axis_mask=0x%02X, position_correct=%d\r\n", 
    //        axis_mask, correct_position);
}

/**
 * @brief  舱门(M2/M3)归位启动
 * @note   方案X：归位完成后门停在开门到位传感器处，坐标设为 home_pos_pulse（=开门目标位置脉冲）
 */
void Alg_DoorHomeSearch(uint8_t door, int64_t home_pos_pulse, uint16_t search_speed, uint16_t fine_speed,
                        uint16_t acceleration, uint16_t deceleration)
{
    if (door < 1 || door > 2) {
        printf("Door home: door must be 1 (M2) or 2 (M3)\r\n");
        return;
    }
    uint8_t axis = door;   // 舱门号 1/2 == 算法轴号 1/2（M2=axis1, M3=axis2）

    // 若已有归位进行中，先终止
    if (g_door_home.stage != DOOR_HOME_STAGE_IDLE) {
        printf("Door home: previous running, aborting\r\n");
        Alg_StopAxis(axis);
        g_door_home.stage = DOOR_HOME_STAGE_IDLE;
    }

    AxisAlg_t* axis_alg = &motionAlg.axis[axis];
    if (axis_alg->alarm) {
        printf("Door %d in alarm state! Clear alarm first.\r\n", door);
        return;
    }
    if (axis_alg->state != ALG_STATE_IDLE) {
        printf("Door %d busy, cannot home\r\n", door);
        return;
    }

    // 填充上下文
    g_door_home.door = door;
    g_door_home.axis = axis;
    g_door_home.home_pos_pulse = home_pos_pulse;
    g_door_home.fine_pps = fine_speed;
    g_door_home.accel = acceleration;
    g_door_home.decel = deceleration;
    g_door_home.timeout_tick = 0;

    // 若门当前已在开门到位（传感器触发），先向关方向回退脱离，再重新搜索
    if (SensorDetect_IsDoorOpen(door)) {
        int64_t backoff_pulse = -Alg_MmToPulse(door, DOOR_HOME_BACKOFF_MM);
        g_door_home.stage = DOOR_HOME_STAGE_BACKOFF;
        Alg_MoveRel(axis, backoff_pulse, DOOR_HOME_FINE_PPS, g_door_home.accel, g_door_home.decel);
        printf("Door %d already at open limit, backoff %dmm first\r\n", door, DOOR_HOME_BACKOFF_MM);
        return;
    }

    // 直接开始往开门方向搜索
    g_door_home.stage = DOOR_HOME_STAGE_SEARCH;
    g_door_home.timeout_tick = HAL_GetTick() + DOOR_HOME_TIMEOUT_MS;
    axis_alg->current_pps = DOOR_HOME_SEARCH_PPS;
    axis_alg->target_pps = fine_speed;
    axis_alg->state = ALG_STATE_DOOR_HOME_SEARCH;
    MC_StartPulse(axis + 1, true, DOOR_HOME_SEARCH_PPS);   // 正向=开门方向（开门坐标增大）
    printf("Door %d home search started, search %d PPS\r\n", door, search_speed);
}

/**
 * @brief  舱门归位脚本处理（每10ms由 Alg_MotionTask 调用）
 * @note   搜索期间门轴状态为 DOOR_HOME_SEARCH，Alg_LimitProtect 的 door_moving
 *         （RUNNING/ACCEL/DECEL）不覆盖该状态，故开门传感器触发不会触发限位停止，
 *         交由本函数“设零完成”处理，避免冲突。
 */
static void Alg_ProcessDoorHome(void)
{
    if (g_door_home.stage == DOOR_HOME_STAGE_IDLE) return;

    uint8_t axis = g_door_home.axis;
    uint8_t door = g_door_home.door;
    AxisAlg_t* axis_alg = &motionAlg.axis[axis];
    uint32_t now = HAL_GetTick();

    // 电机报警：立即终止归位
    if (axis_alg->alarm) {
        printf("Door %d home FAILED: axis alarm\r\n", door);
        Alg_StopAxis(axis);
        g_door_home.stage = DOOR_HOME_STAGE_IDLE;
        return;
    }

    // 阶段1：回退脱离开门传感器
    if (g_door_home.stage == DOOR_HOME_STAGE_BACKOFF) {
        if (axis_alg->state == ALG_STATE_IDLE) {
            // 回退完成，开始往开门方向搜索
            g_door_home.stage = DOOR_HOME_STAGE_SEARCH;
            g_door_home.timeout_tick = now + DOOR_HOME_TIMEOUT_MS;
            axis_alg->current_pps = DOOR_HOME_SEARCH_PPS;
            axis_alg->target_pps = g_door_home.fine_pps;
            axis_alg->state = ALG_STATE_DOOR_HOME_SEARCH;
            MC_StartPulse(axis + 1, true, DOOR_HOME_SEARCH_PPS);
            printf("Door %d backoff done, searching open limit...\r\n", door);
        } else if (axis_alg->state == ALG_STATE_ERROR) {
            printf("Door %d home FAILED: axis error during backoff\r\n", door);
            g_door_home.stage = DOOR_HOME_STAGE_IDLE;
        }
        return;
    }

    // 阶段2：搜索开门到位传感器
    if (g_door_home.stage == DOOR_HOME_STAGE_SEARCH) {
        // 找到开门到位传感器：停 + 设坐标=开门目标位置（方案X）
        if (SensorDetect_IsDoorOpen(door)) {
            Alg_StopAxis(axis);
            axis_alg->current_pulse = g_door_home.home_pos_pulse;
            g_door_home.stage = DOOR_HOME_STAGE_IDLE;
            printf("Door %d home done, position set to %ld pulses\r\n", door, (long)g_door_home.home_pos_pulse);
            return;
        }
        // 超时
        if (now > g_door_home.timeout_tick) {
            printf("Door %d home TIMEOUT!\r\n", door);
            Alg_StopAxis(axis);
            g_door_home.stage = DOOR_HOME_STAGE_IDLE;
            return;
        }
    }
}