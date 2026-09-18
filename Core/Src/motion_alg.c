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

/* 各轴最大速度限制（由 Alg_SetAxisMaxSpeed 设置，从EEPROM系统参数加载） */
static uint32_t axis_max_pps[3] = {5000, 5000, 5000};

/* 限位保护状态（上一周期限位电平，用于上升沿检测） */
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

/* ====================== 轴标定上下文（参数化，支持三轴） ====================== */
/* 每轴回零状态用 AxisHomeState_t home_state 独立表示（见 motion_alg.h），
 * calib_flags 仅保留标定数据有效性标志 */
#define CALIB_FLAG_END_VALID     (1U << 1)
#define CALIB_FLAG_CURRENT_VALID (1U << 2)
#define CALIB_TIMEOUT_MS         300000U
/* 标定/回零路径的起步速度：与普通运动的 ALG_MIN_SPEED 对齐。
 * 原值 1 PPS 低于硬件实际可输出的最低频率（1MHz 基准 + 16 位 ARR ≈ 15.26 PPS），
 * 起步段实际以约 15 PPS 蠕行（M1 约 0.04 mm/s），肉眼看不到动作、频率也不准。 */
#define CALIB_MIN_SPEED          200U

typedef enum {
    CALIB_IDLE = 0,
    CALIB_HOME,
    CALIB_RETURN_ORIGIN_FOR_END,
    CALIB_SEARCH_END,
    CALIB_RETURN_ORIGIN_FOR_MOVE,
    CALIB_MOVE_END
} CalibStage_t;

typedef struct {
    CalibStage_t stage;
    AxisHomeState_t home_state;   /* 每轴回零状态（独立状态，替代 ORIGIN_VALID 标志） */
    uint32_t origin_pulse;
    uint32_t end_pulse;
    uint32_t current_pulse;
    uint32_t calib_flags;
    uint32_t timeout_tick;
} CalibCtx_t;

/* 每轴标定上下文（index = 算法轴号 0-2） */
static CalibCtx_t g_calib[3] = {
    { .stage = CALIB_IDLE, .home_state = AXIS_HOME_UNKNOWN },
    { .stage = CALIB_IDLE, .home_state = AXIS_HOME_UNKNOWN },
    { .stage = CALIB_IDLE, .home_state = AXIS_HOME_UNKNOWN },
};

/* 当前标定活动轴（硬件轴号 1-3，0=无标定进行） */
static uint8_t g_calib_active = 0;

/* M1 归中电机回零方向（走向左限位的 DIR 电平），由 Alg_SetM1HomeDirection 注入
 * （统一来自 Center_Dir 参数），默认 false 保持与硬件一致（DIR LOW 走向左限位） */
static bool s_m1_home_dir = false;

/* 标定/回零路径的运动参数（由 drone_door_fsm 通过 Alg_SetCalibMotionParams 注入）：
 * 直接复用业务流程的运动速度，保证“标定时的机械行为 = 业务时的机械行为”，
 * 避免“标定 5000 / 业务 3000”这类不一致导致标定出的坐标不可信。 */
static uint16_t s_calib_to_origin_pps = 3000;   /* 门轴组：往原点(开门位)方向 = 开门速度 0x0017 */
static uint16_t s_calib_to_end_pps    = 3000;   /* 门轴组：往末端(夹紧位)方向 = 关门速度 0x0018 */
static uint16_t s_calib_accel_pps     = 1000;   /* 门轴组：加减速度 0x0019 */

/* M1 归中轴标定/回零的搜索速度与加速度（独立于门轴）：
 * 复用归中自适应参数 Center_Freq_High(0x0036) / Center_Max_Accel(0x0039)，
 * 由 drone_door_fsm 通过 Alg_SetM1CalibSpeed 注入。
 * 缘由：M1 单边行程 1300mm 远长于门轴 1109mm，与门速度绑在一起不合理。 */
static uint16_t s_m1_calib_pps   = 2000;
static uint16_t s_m1_calib_accel = 1000;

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

/* ---- 轴标定（参数化）内部函数 ---- */
static void Alg_ProcessCalib(void);
static void Calib_StartSearch(uint8_t hw, bool direction, uint32_t speed, uint32_t accel);
static void Calib_StartPositionMove(uint8_t hw, int64_t target, uint32_t speed, uint32_t accel);
static void Calib_CalculateRampTime(uint8_t hw);
static void Calib_Finish(uint8_t hw, bool success);
static void Calib_ProcessRamp(uint8_t hw);
static void Calib_SaveParams(uint8_t hw);
/* 标定传感器抽象：原点/末端传感器查询 */
static bool Calib_OriginActive(uint8_t hw);
static bool Calib_EndActive(uint8_t hw);
/* M1 回零方向：统一由 Center_Dir（Alg_SetM1HomeDirection）决定；M2/M3 保持默认 */
static bool Calib_HomeSearchDir(uint8_t hw);
/* 标定结果 ID 映射（field: 0=origin, 1=end, 2=current, 3=flags） */
static uint16_t Calib_ParamId(uint8_t hw, uint8_t field);
/* 从 Flash 读取单轴 8 项标定数据到 RAM（sync_runtime_pos: 上电初始化时同时恢复运行位置） */
static void Calib_LoadAxisParams(uint8_t hw, bool sync_runtime_pos);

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

    /* 加载三轴标定参数（M1/M2/M3）：速度范围200~50000，加速度范围100~5000
     * 注意：home_state 为 RAM 状态，上电统一为 UNKNOWN（开环断电位置丢失，需重新回零），
     * 不从 Flash 恢复 ORIGIN_VALID；calib_flags 的 END/CURRENT 有效性仍保留用于标定数据 */
    for (uint8_t hw = 1; hw <= 3; hw++) {
        uint8_t alg = hw - 1;
        g_calib[alg].home_state = AXIS_HOME_UNKNOWN;
        Calib_LoadAxisParams(hw, true);   /* 上电：同时恢复运行位置基准 */
    }
    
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
    // 标定中的门轴跳过普通限位保护（标定本身在搜限位）
    bool door_moving = (g_calib[1].stage == CALIB_IDLE && Alg_AxisIsMoving(1)) ||
                       (g_calib[2].stage == CALIB_IDLE && Alg_AxisIsMoving(2));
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
    bool m1_moving = (g_calib[0].stage == CALIB_IDLE) &&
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
        printf("Limit: M1 right limit hit, home centering FAILED (normal stop)\r\n");
    }
    else if (m1_moving && home_left_edge && motionAlg.axis[0].state != ALG_STATE_HOME_SEARCH)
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

        // 轴标定流程优先处理限位，避免被普通归中逻辑抢先终止
        Alg_ProcessCalib();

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

/* ===================== 标定参数 ID 映射 ===================== */
static uint16_t Calib_ParamId(uint8_t hw, uint8_t field)
{
    static const uint16_t ids[3][4] = {
        { PARAM_ID_M1_ORIGIN_PULSE, PARAM_ID_M1_END_PULSE, PARAM_ID_M1_CURRENT_PULSE, PARAM_ID_M1_CALIB_FLAGS },
        { PARAM_ID_M2_ORIGIN_PULSE, PARAM_ID_M2_END_PULSE, PARAM_ID_M2_CURRENT_PULSE, PARAM_ID_M2_CALIB_FLAGS },
        { PARAM_ID_M3_ORIGIN_PULSE, PARAM_ID_M3_END_PULSE, PARAM_ID_M3_CURRENT_PULSE, PARAM_ID_M3_CALIB_FLAGS },
    };
    if (hw < 1 || hw > 3 || field > 3) return 0;
    return ids[hw - 1][field];
}

/* ===================== 标定参数：Flash → RAM 加载 ===================== */
/**
 * @brief  从 Flash 读取单轴 4 项标定结果到 RAM
 * @param  hw 硬件轴号 1-3
 * @param  sync_runtime_pos true=同时把 current_pulse 恢复为运行位置基准（仅上电初始化用）
 * @note   只刷新标定结果（坐标/标志），不改动 home_state（回零状态）。
 *         标定速度/加速度已不再独立保存（复用业务运动参数）。
 *         用于：① 上电初始化；② param_set 改写标定参数后立即生效（无需重启）。
 */
static void Calib_LoadAxisParams(uint8_t hw, bool sync_runtime_pos)
{
    if (hw < 1 || hw > 3) return;

    uint8_t alg = hw - 1;
    uint32_t value;

    if (ParamStorage_Read(Calib_ParamId(hw, 0), &value, sizeof(value)) == STORAGE_OK)
        g_calib[alg].origin_pulse = value;
    if (ParamStorage_Read(Calib_ParamId(hw, 1), &value, sizeof(value)) == STORAGE_OK)
        g_calib[alg].end_pulse = value;
    if (ParamStorage_Read(Calib_ParamId(hw, 2), &value, sizeof(value)) == STORAGE_OK) {
        g_calib[alg].current_pulse = value;
        if (sync_runtime_pos) {
            motionAlg.axis[alg].current_pulse = (int64_t)value;
        }
    }
    if (ParamStorage_Read(Calib_ParamId(hw, 3), &value, sizeof(value)) == STORAGE_OK)
        g_calib[alg].calib_flags = value;
}

/* ===================== 标定传感器抽象 ===================== */
/* 门轴组（并联机构）：两端各自一套开关，任一触发即视为到位（OR）。
 * 两组开关都装在同一个机构的同一端，任一侧可用即可标定，天然冗余。 */
static bool Calib_OriginActive(uint8_t hw)
{
    switch (hw) {
        case 1: return SensorDetect_IsHomeFound();       /* M1: 原点(左)限位 */
        case 2:                                          /* 门轴组: 任一侧开门到位 */
        case 3: return SensorDetect_IsDoorOpen(1) || SensorDetect_IsDoorOpen(2);
        default: return false;
    }
}
static bool Calib_EndActive(uint8_t hw)
{
    switch (hw) {
        case 1: return SensorDetect_IsHomeRightLimit();  /* M1: 右限位 */
        case 2:                                          /* 门轴组: 任一侧夹紧到位 */
        case 3: return SensorDetect_IsDoorClamped(1) || SensorDetect_IsDoorClamped(2);
        default: return false;
    }
}

/* M1 回零方向：统一由 Center_Dir 决定（Alg_SetM1HomeDirection 注入）；
 * M2/M3 门轴保持原默认方向（false） */
static bool Calib_HomeSearchDir(uint8_t hw)
{
    return (hw == 1) ? s_m1_home_dir : false;
}

/* ===================== 门轴组（并联门机构） =====================
 * M2/M3 各带一根丝杆、并联驱动同一套门机构：任何标定动作都必须让两个轴
 * 同时、同向、同速执行，否则两个电机会互相较劲（丢步/异响/报警）。
 *
 * 约定：
 *  - 门轴组统一以 M2(轴2) 为"控制轴"；calib_* 传入轴号 3 时自动归一为 2；
 *  - 组内所有轴的驱动、脉冲频率斜坡、轴状态、标定结果（原点/末端/当前脉冲、
 *    标定标志、速度/加速度）全部成对同步，且**坐标强制同值**；
 *  - 坐标同值是关键：它保证运行期 Alg_SyncMove() 两轴目标一致，
 *    不会出现"只驱动一个电机"的较劲。
 * M1 仍为单轴，不受影响。
 */
static inline bool Calib_IsDoorGroup(uint8_t hw) { return (hw == 2U) || (hw == 3U); }
static inline uint8_t Calib_GroupSize(uint8_t hw) { return Calib_IsDoorGroup(hw) ? 2U : 1U; }
static inline uint8_t Calib_GroupAxisAt(uint8_t hw, uint8_t idx)
{
    if (Calib_IsDoorGroup(hw)) return (idx == 0U) ? 2U : 3U;
    return (idx == 0U) ? hw : 0U;
}

/* 组内各轴允许最大速度中的最小值（保证两轴同速） */
static uint32_t Calib_GroupSpeedLimit(uint8_t hw)
{
    uint32_t lim = 0xFFFFFFFFU;
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t alg = (uint8_t)(Calib_GroupAxisAt(hw, i) - 1U);
        if (axis_max_pps[alg] < lim) lim = axis_max_pps[alg];
    }
    return lim;
}

/* 取标定/回零本次运动要用的速度与加速度：
 *   M1（归中轴）      → 归中自适应参数注入的独立值
 *   M2/M3（门轴组）  → 业务开门/关门速度（to_end=false 取开门，true 取关门） */
static uint16_t Calib_MoveSpeed(uint8_t hw, bool to_end)
{
    if (hw == 1U) return s_m1_calib_pps;
    return to_end ? s_calib_to_end_pps : s_calib_to_origin_pps;
}
static uint16_t Calib_MoveAccel(uint8_t hw)
{
    return (hw == 1U) ? s_m1_calib_accel : s_calib_accel_pps;
}

/* 组内所有轴同时启动脉冲（同向同速） */
static void Calib_DriveStart(uint8_t hw, bool direction, uint32_t pps)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        MC_StartPulse(Calib_GroupAxisAt(hw, i), direction, pps);
    }
}

/* 组内所有轴同时停止 */
static void Calib_DriveStop(uint8_t hw)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        Alg_StopAxis((uint8_t)(Calib_GroupAxisAt(hw, i) - 1U));
    }
}

/* 组内所有轴设置同一轴状态（保持标定阶段状态一致） */
static void Calib_SetGroupState(uint8_t hw, AlgState_t st)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        motionAlg.axis[Calib_GroupAxisAt(hw, i) - 1U].state = st;
    }
}

/* 组内所有轴设置同一回零状态 */
static void Calib_SetGroupHomeState(uint8_t hw, AxisHomeState_t st)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        g_calib[Calib_GroupAxisAt(hw, i) - 1U].home_state = st;
    }
}

/* 组内所有轴设置同一脉冲坐标（保证两轴坐标恒等） */
static void Calib_SetGroupPulse(uint8_t hw, int64_t pulse)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        motionAlg.axis[Calib_GroupAxisAt(hw, i) - 1U].current_pulse = pulse;
    }
}

/* 停止组内所有轴，并把坐标对齐为"按运动方向取先到者"，返回对齐后的坐标。
 * 说明：同一次 10ms 轮询内两侧可能同时触发，无法分辨"谁先"；按方向取走得少的
 * 那一侧与"先触发侧"物理等价，且更保守（不会顶死）。
 * 两轴坐标对齐后强制同值，供落盘与后续绝对位置运动使用。 */
static int64_t Calib_StopGroupAlign(uint8_t hw, bool moving_positive)
{
    int64_t p = motionAlg.axis[Calib_GroupAxisAt(hw, 0) - 1U].current_pulse;

    for (uint8_t i = 1; i < Calib_GroupSize(hw); i++) {
        int64_t q = motionAlg.axis[Calib_GroupAxisAt(hw, i) - 1U].current_pulse;
        if (moving_positive) { if (q < p) p = q; }
        else                 { if (q > p) p = q; }
    }

    /* 现场诊断：打印两侧原始坐标与差值（= 两侧限位安装偏差 Δp） */
    if (Calib_GroupSize(hw) > 1U) {
        printf("Door group stop: M2=%ld M3=%ld (diff=%ld pulse) -> align %ld\r\n",
               (long)motionAlg.axis[1].current_pulse,
               (long)motionAlg.axis[2].current_pulse,
               (long)(motionAlg.axis[2].current_pulse - motionAlg.axis[1].current_pulse),
               (long)p);
    }

    Calib_DriveStop(hw);
    Calib_SetGroupPulse(hw, p);
    return p;
}

/* ===================== 标定内部函数 ===================== */
static void Calib_CalculateRampTime(uint8_t hw)
{
    uint32_t now = HAL_GetTick();

    /* 组内所有轴用同一套斜坡参数（同一时刻起算），保证两轴速度曲线完全一致 */
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t alg = (uint8_t)(Calib_GroupAxisAt(hw, i) - 1U);
        AxisAlg_t *axis = &motionAlg.axis[alg];
        uint32_t speed_diff = (axis->target_pps > axis->current_pps)
                            ? axis->target_pps - axis->current_pps
                            : axis->current_pps - axis->target_pps;
        uint32_t accel = axis->acceleration;

        if (accel == 0) accel = ALG_MIN_ACCELERATION;
        axis->ramp_time = (uint32_t)(((uint64_t)speed_diff * 1000ULL) / accel);
        if (axis->ramp_time < 20U) axis->ramp_time = 20U;
        axis->ramp_start_speed = axis->current_pps;
        axis->ramp_start_time = now;
        axis->state = (axis->target_pps > axis->current_pps)
                    ? ALG_STATE_ACCELERATING : ALG_STATE_DECELERATING;
    }
}

/* 标定搜索启动：向目标方向搜索，组内所有轴同时同向同速 */
static void Calib_StartSearch(uint8_t hw, bool direction, uint32_t speed, uint32_t accel)
{
    uint8_t alg = hw - 1;
    CalibCtx_t *cc = &g_calib[alg];
    int64_t search_target = direction ? INT64_MAX / 4 : INT64_MIN / 4;

    /* 同速保护：取组内最小的轴最大速度，保证两轴速度一致 */
    uint32_t lim = Calib_GroupSpeedLimit(hw);
    if (speed > lim) speed = lim;

    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        AxisAlg_t *axis = &motionAlg.axis[Calib_GroupAxisAt(hw, i) - 1U];
        axis->target_pulse = search_target;
        axis->current_pps = CALIB_MIN_SPEED;
        axis->target_pps = speed;
        axis->acceleration = accel;
        axis->deceleration = accel;
        axis->direction = direction;
    }
    Calib_CalculateRampTime(hw);
    Calib_DriveStart(hw, direction, CALIB_MIN_SPEED);
    cc->timeout_tick = HAL_GetTick() + CALIB_TIMEOUT_MS;
}

/* 标定定位运动启动：运动到指定脉冲位置（组内同时同向） */
static void Calib_StartPositionMove(uint8_t hw, int64_t target, uint32_t speed, uint32_t accel)
{
    uint8_t alg = hw - 1;
    CalibCtx_t *cc = &g_calib[alg];
    /* 方向由控制轴决定，两轴必须同向（避免两轴起点不同时反向较劲） */
    bool dir = (target > motionAlg.axis[alg].current_pulse);

    uint32_t lim = Calib_GroupSpeedLimit(hw);
    if (speed > lim) speed = lim;

    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        AxisAlg_t *axis = &motionAlg.axis[Calib_GroupAxisAt(hw, i) - 1U];
        axis->target_pulse = target;
        axis->current_pps = CALIB_MIN_SPEED;
        axis->target_pps = speed;
        axis->acceleration = accel;
        axis->deceleration = accel;
        axis->direction = dir;
    }
    Calib_CalculateRampTime(hw);
    Calib_DriveStart(hw, dir, CALIB_MIN_SPEED);
    cc->timeout_tick = HAL_GetTick() + CALIB_TIMEOUT_MS;
}

/* 标定结果落盘：组内所有轴写同一组值（坐标/标志强制同值） */
static void Calib_SaveParams(uint8_t hw)
{
    uint8_t alg = hw - 1;
    CalibCtx_t *cc = &g_calib[alg];
    uint32_t origin = cc->origin_pulse;
    uint32_t end = cc->end_pulse;
    uint32_t current = cc->current_pulse;
    uint32_t flags = cc->calib_flags;

    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t h = Calib_GroupAxisAt(hw, i);
        CalibCtx_t *ci = &g_calib[h - 1U];
        /* 同步各自的 RAM 上下文，保证 calib_params 2/3 显示一致 */
        ci->origin_pulse  = origin;
        ci->end_pulse     = end;
        ci->current_pulse = current;
        ci->calib_flags   = flags;

        ParamStorage_Write(Calib_ParamId(h, 0), &origin, sizeof(origin));
        ParamStorage_Write(Calib_ParamId(h, 1), &end, sizeof(end));
        ParamStorage_Write(Calib_ParamId(h, 2), &current, sizeof(current));
        ParamStorage_Write(Calib_ParamId(h, 3), &flags, sizeof(flags));
    }
}

static void Calib_Finish(uint8_t hw, bool success)
{
    Calib_DriveStop(hw);
    if (!success) {
        Calib_SetGroupState(hw, ALG_STATE_ERROR);
        Calib_SetGroupHomeState(hw, AXIS_HOME_FAILED);   /* 回零失败 */
        printf("Axis %d calibration operation failed\r\n", hw);
    }
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        g_calib[Calib_GroupAxisAt(hw, i) - 1U].stage = CALIB_IDLE;
    }
    g_calib_active = 0;
}

/* 标定速度斜坡（加速段由通用斜坡处理，保持标定阶段状态）；组内同步推进 */
static void Calib_ProcessRamp(uint8_t hw)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t alg = (uint8_t)(Calib_GroupAxisAt(hw, i) - 1U);
        AxisAlg_t *axis = &motionAlg.axis[alg];
        AlgState_t calib_state = axis->state;

        if (axis->current_pps < axis->target_pps) {
            axis->state = ALG_STATE_ACCELERATING;
            Alg_ProcessRamp(alg);
            if (axis->state == ALG_STATE_ACCELERATING || axis->state == ALG_STATE_RUNNING)
                axis->state = calib_state;
        }
    }
}

/* 组内已进入减速的轴推进减速斜坡（保证两轴减速曲线一致） */
static void Calib_ProcessDecel(uint8_t hw)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t alg = (uint8_t)(Calib_GroupAxisAt(hw, i) - 1U);
        if (motionAlg.axis[alg].state == ALG_STATE_DECELERATING) {
            Alg_ProcessRamp(alg);
        }
    }
}

/* “剩余距离 ≤ 刹车距离 → 转减速”判定（单轴） */
static void Calib_ApproachEnd(uint8_t alg)
{
    AxisAlg_t *axis = &motionAlg.axis[alg];

    if (axis->state != ALG_STATE_CALIB_TO_END || axis->current_pps == 0U) return;

    int64_t remain = axis->target_pulse - axis->current_pulse;
    if (remain < 0) remain = -remain;
    uint32_t brake_pulses = (axis->current_pps * axis->current_pps) / (2U * axis->deceleration)
                          + (axis->current_pps * 2U);
    if (remain > 0 && (uint64_t)remain <= (uint64_t)brake_pulses) {
        axis->target_pps = 0;
        axis->ramp_start_speed = axis->current_pps;
        axis->ramp_start_time = HAL_GetTick();
        axis->ramp_time = (axis->ramp_start_speed * 1000U) / axis->deceleration;
        if (axis->ramp_time < 5U) axis->ramp_time = 5U;
        axis->state = ALG_STATE_DECELERATING;
    }
}

/* 标定主处理：每10ms周期处理标定中轴 */
static void Alg_ProcessCalib(void)
{
    if (g_calib_active == 0) return;

    uint8_t hw = g_calib_active;
    uint8_t alg = hw - 1;
    CalibCtx_t *cc = &g_calib[alg];
    AxisAlg_t *axis = &motionAlg.axis[alg];
    uint32_t now = HAL_GetTick();

    /* 兜底：标定阶段已回到 IDLE 却仍占用活动标志（异常分支退出）→ 立即释放，
     * 否则所有 calib_* 命令会永久报 "busy or alarm" */
    if (cc->stage == CALIB_IDLE) {
        g_calib_active = 0;
        return;
    }

    /* 回程到原点：空闲且原点有效 → 确认原点并进入下一段 */
    if (axis->state == ALG_STATE_IDLE && Calib_OriginActive(hw)) {
        /* 原点 = 开门位：组内所有轴坐标清零并强制同值 */
        Calib_SetGroupPulse(hw, 0);
        cc->current_pulse = 0;
        cc->origin_pulse = 0;
        Calib_SetGroupHomeState(hw, AXIS_HOME_HOMED);   /* 回零状态：已回零 */
        cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
        Calib_SaveParams(hw);
        if (cc->stage == CALIB_RETURN_ORIGIN_FOR_END) {
            cc->stage = CALIB_SEARCH_END;
            Calib_StartSearch(hw, true, Calib_MoveSpeed(hw, true), Calib_MoveAccel(hw));
            Calib_SetGroupState(hw, ALG_STATE_CALIB_END_SEARCH);
            printf("Axis %d origin confirmed, end search started\r\n", hw);
        } else if (cc->stage == CALIB_RETURN_ORIGIN_FOR_MOVE) {
            cc->stage = CALIB_MOVE_END;
            Calib_StartPositionMove(hw, (int64_t)cc->end_pulse, Calib_MoveSpeed(hw, true), Calib_MoveAccel(hw));
            Calib_SetGroupState(hw, ALG_STATE_CALIB_TO_END);
            printf("Axis %d origin confirmed, move to end started\r\n", hw);
        }
        return;
    }

    /* 报警/超时 → 失败 */
    if (axis->alarm || now > cc->timeout_tick) {
        Calib_Finish(hw, false);
        return;
    }

    /* 运动到末端段完成判定（必须以「标定阶段」为准，不能只认 axis->state）：
     * PWM 脉冲中断里的 Alg_UpdatePosition() 在到位时会直接把 state 置为
     * ALG_STATE_IDLE 并拉停脉冲，此时下方以 state==ALG_STATE_CALIB_TO_END 为入口的
     * 分支不会被进入，完成事件永久丢失 → cc->stage 停在 CALIB_MOVE_END、
     * g_calib_active 不释放，后续 calib_* 命令一直报 "busy or alarm"。
     * 故此处按阶段补一次判定。 */
    if (cc->stage == CALIB_MOVE_END && axis->state == ALG_STATE_IDLE) {
        if (axis->current_pulse >= 0 && axis->current_pulse <= UINT32_MAX) {
            /* 组内两轴目标相同，到位后再次强制同值 */
            Calib_SetGroupPulse(hw, axis->current_pulse);
            cc->current_pulse = (uint32_t)axis->current_pulse;
            cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
            Calib_SaveParams(hw);
            for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
                g_calib[Calib_GroupAxisAt(hw, i) - 1U].stage = CALIB_IDLE;
            }
            g_calib_active = 0;
            printf("Axis %d moved to end position\r\n", hw);
        } else {
            Calib_Finish(hw, false);
        }
        return;
    }

    /* 搜索阶段：原点搜索 / 末端搜索 */
    if (axis->state == ALG_STATE_CALIB_HOME || axis->state == ALG_STATE_CALIB_END_SEARCH) {
        Calib_ProcessRamp(hw);

        if (cc->stage == CALIB_HOME && Calib_OriginActive(hw)) {
            /* 原点 = 开门位：两轴同时停，坐标清零（同值） */
            Calib_DriveStop(hw);
            Calib_SetGroupPulse(hw, 0);
            cc->origin_pulse = 0;
            cc->current_pulse = 0;
            Calib_SetGroupHomeState(hw, AXIS_HOME_HOMED);   /* 回零状态：已回零 */
            cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
            Calib_SaveParams(hw);
            for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
                g_calib[Calib_GroupAxisAt(hw, i) - 1U].stage = CALIB_IDLE;
            }
            g_calib_active = 0;
            printf("Axis %d origin found, position cleared and saved\r\n", hw);
            return;
        }

        if (cc->stage == CALIB_SEARCH_END && Calib_EndActive(hw)) {
            /* 两侧任一触发即停两轴；取“按方向先到者”的坐标并强制两轴同值 */
            int64_t pos = Calib_StopGroupAlign(hw, axis->direction);
            if (pos < 0 || pos > (int64_t)UINT32_MAX) {
                Calib_Finish(hw, false);
                printf("Axis %d end pulse out of uint32 range\r\n", hw);
                return;
            }
            cc->end_pulse = (uint32_t)pos;
            cc->current_pulse = cc->end_pulse;
            cc->calib_flags |= CALIB_FLAG_END_VALID | CALIB_FLAG_CURRENT_VALID;
            Calib_SaveParams(hw);
            for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
                g_calib[Calib_GroupAxisAt(hw, i) - 1U].stage = CALIB_IDLE;
            }
            g_calib_active = 0;
            printf("Axis %d end found, position %lu pulses saved\r\n",
                   hw, (unsigned long)cc->end_pulse);
            return;
        }
    }

    /* 回原点段（返程搜索） */
    if (axis->state == ALG_STATE_CALIB_TO_ORIGIN) {
        Calib_ProcessRamp(hw);
        if (Calib_OriginActive(hw)) {
            Calib_DriveStop(hw);
            Calib_SetGroupPulse(hw, 0);
            cc->current_pulse = 0;
            Calib_SetGroupHomeState(hw, AXIS_HOME_HOMED);   /* 回零状态：已回零 */
            cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
            Calib_SaveParams(hw);
            Calib_SetGroupState(hw, ALG_STATE_IDLE);
            /* 下一次10ms周期才启动第二段，保证先停稳、清零，再从最小速度加速 */
            if (cc->stage == CALIB_RETURN_ORIGIN_FOR_END) {
                cc->stage = CALIB_SEARCH_END;
                Calib_StartSearch(hw, true, Calib_MoveSpeed(hw, true), Calib_MoveAccel(hw));
                Calib_SetGroupState(hw, ALG_STATE_CALIB_END_SEARCH);
                printf("Axis %d origin confirmed, end search started\r\n", hw);
            } else if (cc->stage == CALIB_RETURN_ORIGIN_FOR_MOVE) {
                cc->stage = CALIB_MOVE_END;
                Calib_StartPositionMove(hw, (int64_t)cc->end_pulse, Calib_MoveSpeed(hw, true), Calib_MoveAccel(hw));
                Calib_SetGroupState(hw, ALG_STATE_CALIB_TO_END);
                printf("Axis %d origin confirmed, move to end started\r\n", hw);
            }
            return;
        }
    }

    /* 运动到末端段（组内所有轴同步推进加速/减速/接近判定） */
    if (axis->state == ALG_STATE_CALIB_TO_END) {
        Calib_ProcessRamp(hw);
        Calib_ProcessDecel(hw);
        for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
            Calib_ApproachEnd((uint8_t)(Calib_GroupAxisAt(hw, i) - 1U));
        }

        /* 减速到位（Alg_ProcessRamp 减速到 0 → IDLE）→ 完成 */
        if (axis->state == ALG_STATE_IDLE) {
            if (axis->current_pulse >= 0 && axis->current_pulse <= UINT32_MAX) {
                Calib_SetGroupPulse(hw, axis->current_pulse);
                cc->current_pulse = (uint32_t)axis->current_pulse;
                cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
                Calib_SaveParams(hw);
                for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
                    g_calib[Calib_GroupAxisAt(hw, i) - 1U].stage = CALIB_IDLE;
                }
                g_calib_active = 0;
                printf("Axis %d moved to end position\r\n", hw);
            } else {
                Calib_Finish(hw, false);
            }
        }
    }
}

void Alg_SetM1HomeDirection(bool dir)
{
    s_m1_home_dir = dir;
    printf("M1 home direction set to %s\r\n", dir ? "FWD" : "BWD");
}

/* 门轴组归一：并联门机构（M2/M3 各带丝杆驱动同一机构）必须成对标定，
 * calib_* 传入轴 3 时一律归到控制轴 2 */
static uint8_t Calib_NormalizeHw(uint8_t hw)
{
    if (hw == 3U) {
        printf("Door group: M2/M3 are parallel-driven, calibrate as a group (use axis 2)\r\n");
        return 2U;
    }
    return hw;
}

/* 组内任一轴不空闲或报警 → 不允许启动（避免只驱动一个轴造成较劲） */
static bool Calib_GroupBusyOrAlarm(uint8_t hw)
{
    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t alg = (uint8_t)(Calib_GroupAxisAt(hw, i) - 1U);
        if (motionAlg.axis[alg].state != ALG_STATE_IDLE || motionAlg.axis[alg].alarm) return true;
    }
    return false;
}

void Alg_CalibHome(uint8_t hw)
{
    hw = Calib_NormalizeHw(hw);
    CalibCtx_t *cc = &g_calib[hw - 1U];

    if (g_calib_active != 0 || Calib_GroupBusyOrAlarm(hw)) {
        printf("Axis %d home busy or alarm\r\n", hw);
        return;
    }
    cc->stage = CALIB_HOME;
    g_calib_active = hw;
    if (Calib_OriginActive(hw)) {
        /* 已在开门位：两轴停止、坐标清零（同值） */
        Calib_DriveStop(hw);
        Calib_SetGroupPulse(hw, 0);
        cc->origin_pulse = 0;
        cc->current_pulse = 0;
        Calib_SetGroupHomeState(hw, AXIS_HOME_HOMED);   /* 回零状态：已回零 */
        cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
        Calib_SaveParams(hw);
        cc->stage = CALIB_IDLE;
        g_calib_active = 0;
        printf("Axis %d origin already active, position cleared\r\n", hw);
        return;
    }
    Calib_SetGroupHomeState(hw, AXIS_HOME_HOMING);   /* 回零状态：回零中 */
    Calib_StartSearch(hw, Calib_HomeSearchDir(hw), Calib_MoveSpeed(hw, false), Calib_MoveAccel(hw));
    Calib_SetGroupState(hw, ALG_STATE_CALIB_HOME);
    printf("Axis %d origin search started: speed=%u accel=%u\r\n",
           hw, (unsigned)Calib_MoveSpeed(hw, false), (unsigned)Calib_MoveAccel(hw));
}

void Alg_CalibCalibrateEnd(uint8_t hw)
{
    hw = Calib_NormalizeHw(hw);
    AxisAlg_t *axis = &motionAlg.axis[hw - 1U];
    CalibCtx_t *cc = &g_calib[hw - 1U];

    if (g_calib_active != 0 || Calib_GroupBusyOrAlarm(hw)) {
        printf("Axis %d end calibration busy or alarm\r\n", hw);
        return;
    }
    if (Calib_EndActive(hw)) {
        /* 已在夹紧位：两轴停并强制同值 */
        int64_t pos = axis->current_pulse;
        if (pos < 0 || pos > (int64_t)UINT32_MAX) {
            printf("Axis %d current end pulse out of uint32 range\r\n", hw);
            return;
        }
        Calib_DriveStop(hw);
        Calib_SetGroupPulse(hw, pos);
        cc->end_pulse = (uint32_t)pos;
        cc->current_pulse = cc->end_pulse;
        cc->calib_flags |= CALIB_FLAG_END_VALID | CALIB_FLAG_CURRENT_VALID;
        Calib_SaveParams(hw);
        printf("Axis %d end limit already active, position %lu pulses saved\r\n",
               hw, (unsigned long)cc->end_pulse);
        return;
    }
    cc->stage = CALIB_RETURN_ORIGIN_FOR_END;
    g_calib_active = hw;
    if (Calib_OriginActive(hw)) {
        Calib_DriveStop(hw);
        Calib_SetGroupPulse(hw, 0);
        cc->current_pulse = 0;
        Calib_SetGroupState(hw, ALG_STATE_IDLE);
        return;
    }
    Calib_StartSearch(hw, Calib_HomeSearchDir(hw), Calib_MoveSpeed(hw, false), Calib_MoveAccel(hw));
    Calib_SetGroupState(hw, ALG_STATE_CALIB_TO_ORIGIN);
    printf("Axis %d end calibration: returning to origin\r\n", hw);
}

void Alg_CalibMoveToEnd(uint8_t hw)
{
    hw = Calib_NormalizeHw(hw);
    CalibCtx_t *cc = &g_calib[hw - 1U];

    if (g_calib_active != 0 || Calib_GroupBusyOrAlarm(hw)) {
        printf("Axis %d move-to-end busy or alarm\r\n", hw);
        return;
    }
    if ((cc->calib_flags & CALIB_FLAG_END_VALID) == 0) {
        printf("Axis %d end position is not calibrated\r\n", hw);
        return;
    }
    cc->stage = CALIB_RETURN_ORIGIN_FOR_MOVE;
    g_calib_active = hw;
    if (Calib_OriginActive(hw)) {
        Calib_DriveStop(hw);
        Calib_SetGroupPulse(hw, 0);
        Calib_SetGroupState(hw, ALG_STATE_IDLE);
        return;
    }
    Calib_StartSearch(hw, Calib_HomeSearchDir(hw), Calib_MoveSpeed(hw, false), Calib_MoveAccel(hw));
    Calib_SetGroupState(hw, ALG_STATE_CALIB_TO_ORIGIN);
    printf("Axis %d move-to-end: returning to origin\r\n", hw);
}

void Alg_CalibSavePosition(uint8_t hw)
{
    hw = Calib_NormalizeHw(hw);
    CalibCtx_t *cc = &g_calib[hw - 1U];

    if (cc->stage != CALIB_IDLE || Calib_GroupBusyOrAlarm(hw)) {
        printf("Axis %d is moving, cannot save position\r\n", hw);
        return;
    }
    int64_t pos = motionAlg.axis[hw - 1U].current_pulse;
    if (pos < 0) {
        printf("Axis %d position is negative, cannot save as uint32\r\n", hw);
        return;
    }
    Calib_SetGroupPulse(hw, pos);          /* 两轴坐标强制同值 */
    cc->current_pulse = (uint32_t)pos;
    cc->calib_flags |= CALIB_FLAG_CURRENT_VALID;
    Calib_SaveParams(hw);
    printf("Axis %d current position saved: %lu pulses\r\n",
           hw, (unsigned long)cc->current_pulse);
}

/**
 * @brief  注入标定/回零路径使用的运动参数（由 drone_door_fsm 调用）
 * @param  to_origin_pps 往原点(开门位)方向速度 PPS（= 开门速度 0x0017）
 * @param  to_end_pps    往末端(夹紧位)方向速度 PPS（= 关门速度 0x0018）
 * @param  accel_pps     加减速度 PPS/s（= 0x0019）
 * @note   标定不再使用独立的 0x001E~0x0021 等参数，直接复用业务运动速度，
 *         避免“标定速度 ≠ 业务速度”导致标定出的坐标在实际业务中不可信。
 *         原 Alg_CalibSetParam() 已删除（已无独立可设的标定速度）。
 */
void Alg_SetCalibMotionParams(uint16_t to_origin_pps, uint16_t to_end_pps, uint16_t accel_pps)
{
    if (to_origin_pps >= ALG_MIN_SPEED)        s_calib_to_origin_pps = to_origin_pps;
    if (to_end_pps    >= ALG_MIN_SPEED)        s_calib_to_end_pps    = to_end_pps;
    if (accel_pps     >= ALG_MIN_ACCELERATION) s_calib_accel_pps     = accel_pps;
}

/**
 * @brief  注入 M1 归中轴标定/回零的搜索速度与加速度（只影响 M1）
 * @param  pps       搜索速度 PPS（= Center_Freq_High 0x0036）
 * @param  accel_pps 搜索加速度 PPS/s（= Center_Max_Accel 0x0039）
 * @note   M1 行程远长于门轴，需要独立于门速度调；未调用时用内置默认 2000/1000。
 */
void Alg_SetM1CalibSpeed(uint16_t pps, uint16_t accel_pps)
{
    if (pps       >= ALG_MIN_SPEED)        s_m1_calib_pps   = pps;
    if (accel_pps >= ALG_MIN_ACCELERATION) s_m1_calib_accel = accel_pps;
}

/**
 * @brief  从 Flash 重新加载标定参数到 RAM（param_set 直接改写 Flash 后同步，立即生效）
 * @param  hw_axis 0=全部轴；1~3=指定轴
 * @note   param_set 只写 Flash，若不调用本函数，calib_params 显示与实际运行仍用旧值
 *         （需重启才生效）；本函数只刷新标定数据，不改动 home_state 与运行位置基准
 */
void Alg_CalibReloadParams(uint8_t hw_axis)
{
    if (hw_axis == 0) {
        for (uint8_t hw = 1; hw <= 3; hw++) {
            Calib_LoadAxisParams(hw, false);
        }
        printf("Calib params reloaded from Flash (all axes)\r\n");
        return;
    }
    if (hw_axis > 3) return;
    Calib_LoadAxisParams(hw_axis, false);
    printf("Calib params reloaded from Flash (axis %u)\r\n", hw_axis);
}

void Alg_CalibPrintParams(uint8_t hw)
{
    hw = Calib_NormalizeHw(hw);

    for (uint8_t i = 0; i < Calib_GroupSize(hw); i++) {
        uint8_t h = Calib_GroupAxisAt(hw, i);
        uint8_t alg = (uint8_t)(h - 1U);
        CalibCtx_t *cc = &g_calib[alg];
        const char* hs = (cc->home_state == AXIS_HOME_HOMED) ? "HOMED" :
                         (cc->home_state == AXIS_HOME_HOMING) ? "HOMING" :
                         (cc->home_state == AXIS_HOME_FAILED) ? "FAILED" : "UNKNOWN";
        printf("=== Axis %d Saved Parameters ===\r\n", h);
        printf("Home state: %s\r\n", hs);
        /* 速度/加速度已统一走业务运动参数（0x0017~0x0019），此处不再独立保存 */
        printf("Origin: %lu pulses\r\n", (unsigned long)cc->origin_pulse);
        printf("End position: %lu pulses\r\n", (unsigned long)cc->end_pulse);
        printf("Current position: %lu pulses\r\n", (unsigned long)cc->current_pulse);
        printf("Flags: 0x%08lX [end=%s, current=%s]\r\n",
               (unsigned long)cc->calib_flags,
               (cc->calib_flags & CALIB_FLAG_END_VALID) ? "VALID" : "INVALID",
               (cc->calib_flags & CALIB_FLAG_CURRENT_VALID) ? "VALID" : "INVALID");
        printf("Runtime position: %ld pulses\r\n", (long)motionAlg.axis[alg].current_pulse);
        printf("===========================\r\n");
    }

    if (Calib_GroupSize(hw) > 1U) {
        printf("Door group: M2=%ld M3=%ld (diff=%ld pulse), flags M2=0x%08lX M3=0x%08lX\r\n",
               (long)motionAlg.axis[1].current_pulse,
               (long)motionAlg.axis[2].current_pulse,
               (long)(motionAlg.axis[2].current_pulse - motionAlg.axis[1].current_pulse),
               (unsigned long)g_calib[1].calib_flags,
               (unsigned long)g_calib[2].calib_flags);
    }
}

bool Alg_CalibIsBusy(void)
{
    return g_calib_active != 0;
}

bool Alg_CalibIsOriginValid(uint8_t hw_axis)
{
    if (hw_axis < 1 || hw_axis > 3) return false;
    return (g_calib[hw_axis - 1].home_state == AXIS_HOME_HOMED);
}

uint32_t Alg_CalibGetEndPulse(uint8_t hw_axis)
{
    if (hw_axis < 1 || hw_axis > 3) return 0;
    return g_calib[hw_axis - 1].end_pulse;
}

AxisHomeState_t Alg_GetAxisHomeState(uint8_t hw_axis)
{
    if (hw_axis < 1 || hw_axis > 3) return AXIS_HOME_UNKNOWN;
    return g_calib[hw_axis - 1].home_state;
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
    g_door_home.stage = DOOR_HOME_STAGE_IDLE;
    for (uint8_t a = 0; a < 3; a++) {
        g_calib[a].stage = CALIB_IDLE;
    }
    g_calib_active = 0;
    
    printf("All motion stopped. Emergency: %s\r\n", emergency ? "YES" : "NO");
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
 * @brief  设置轴当前脉冲位置（由外部驱动方如 center_fsm 每周期同步，供 UI/status 显示）
 * @param  axis: 轴编号 (0-2)
 * @param  pulse: 当前脉冲位置
 * @retval None
 */
void Alg_SetAxisPosition(uint8_t axis, int64_t pulse)
{
    if (axis >= 3) return;
    motionAlg.axis[axis].current_pulse = pulse;
}

/**
 * @brief  设置轴当前实时速度（由外部驱动方如 center_fsm 每周期同步，供 UI/status 显示）
 * @param  axis: 轴编号 (0-2)
 * @param  pps: 当前速度 PPS
 * @retval None
 */
void Alg_SetAxisSpeed(uint8_t axis, uint32_t pps)
{
    if (axis >= 3) return;
    motionAlg.axis[axis].current_pps = pps;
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