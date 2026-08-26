/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    center_fsm.c
  * @brief   归中电机(M1)自适应居中推动状态机实现
  *
  *          四段式速度控制：状态机仅切换目标速度，本模块内按 MAX_ACCEL
  *          梯形加减速（与 motion_alg 相同的线性斜坡原理）平滑逼近目标，
  *          杜绝阶段切换时频率跳变。
  *
  *          位置跟踪基于 MC_GetHwPos(1)（硬件脉冲计数，回零时清零）。
  *          演示模式用虚拟位置参数（mm→脉冲）模拟 FSR/光电触发。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "center_fsm.h"
#include "motor_control.h"
#include "sensor_detect.h"
#include "motion_alg.h"        /* Alg_MmToPulse */
#include "param_storage.h"
#include "stm32f4xx_hal.h"
#include <string.h>
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 出厂默认参数（param_storage 无有效值时使用；Init 时从存储加载覆盖） */
#define CENTER_FREQ_HIGH_DEFAULT       2000U      /* 高速接近 PPS */
#define CENTER_FREQ_MID_DEFAULT        800U       /* 中速推动 PPS */
#define CENTER_FREQ_LOW_DEFAULT        100U       /* 极低速蠕行 PPS */
#define CENTER_MAX_ACCEL_DEFAULT       1000U      /* 加减速斜率 PPS/s */
#define CENTER_TIMEOUT_DEFAULT         5000U      /* LOW 阶段超时 ms（单侧FSR等另一侧） */
#define CENTER_HIGH_TIMEOUT_DEFAULT    60000U     /* HIGH 阶段超时 ms */
#define CENTER_MID_TIMEOUT_DEFAULT     60000U     /* MID 阶段超时 ms */
#define CENTER_MAX_SAFE_PULSES_DEFAULT 520000UL   /* 空载上限：1300mm×400脉冲/mm，待标定 */

/* 演示虚拟位置默认（mm，从原点起算，左右可不对称；可 set_param 调整） */
#define DEMO_PHOTO_L_DEFAULT           30U
#define DEMO_PHOTO_R_DEFAULT           34U
#define DEMO_FSR_L_DEFAULT             35U
#define DEMO_FSR_R_DEFAULT             36U

/* 回零专用参数 */
#define CENTER_HOME_SPEED_PPS          1000U       /* 回零蠕行速度 PPS */
#define CENTER_OPENING_SPEED_PPS        3000U       /* 前置张开回限位速度 PPS（快于 find_home 蠕行，覆盖远距离回张） */
#define CENTER_HOME_BACKOFF_MM         5U         /* 已在原点时先退开距离 mm */
#define CENTER_HOME_TIMEOUT_MS         120000U    /* 回零/张开超时 ms（3000PPS×120s≈900mm，覆盖绝大多数起始位置） */

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

typedef struct {
    /* ---- 运行参数（RAM，Init 时从 param_storage 加载） ---- */
    uint16_t freq_high;                 /* 高速接近 PPS */
    uint16_t freq_mid;                  /* 中速推动 PPS */
    uint16_t freq_low;                  /* 极低速蠕行 PPS */
    uint16_t max_accel;                 /* 加减速斜率 PPS/s */
    uint16_t timeout_ms;                /* LOW 阶段超时 ms（单侧FSR等另一侧） */
    uint16_t high_timeout_ms;           /* HIGH 阶段超时 ms */
    uint16_t mid_timeout_ms;            /* MID 阶段超时 ms */
    uint32_t max_safe_pulses;           /* 空载保护上限（硬件标定） */

    /* ---- 演示虚拟位置（mm，从原点起算） ---- */
    uint16_t demo_photo_l_mm;
    uint16_t demo_photo_r_mm;
    uint16_t demo_fsr_l_mm;
    uint16_t demo_fsr_r_mm;

    /* ---- 方向 / 原点 ---- */
    uint8_t  direction;                 /* 1=DIR高走向左限位(回零方向), 0=DIR低走向左限位 */
    bool     home_valid;                /* 原点有效标志（持久化到 Flash） */

    /* ---- 运行状态 ---- */
    CenterState_t state;
    CenterErr_t   err;
    CenterStage_t stage;
    bool     demo_mode;                 /* 演示模式（虚拟传感器） */
    bool     demo_pending;              /* 等待回零完成后自动启动演示 */

    /* ---- 安全软限位（外部传入，脉冲） ---- */
    uint32_t soft_limit_pulses;

    /* ---- 速度控制（梯形加减速） ---- */
    uint32_t current_pps;
    uint32_t target_pps;
    uint32_t ramp_start_pps;
    uint32_t ramp_start_tick;
    uint32_t ramp_time_ms;

    /* ---- 任务时间/位置 ---- */
    int64_t  start_pulse;               /* 本次任务起始硬件脉冲 */
    uint32_t run_start_tick;            /* 归中开始时刻 */
    uint32_t opening_start_tick;        /* 前置张开开始时刻 */
    uint32_t stage_start_tick;          /* 当前推动阶段(HIGH/MID/LOW)开始时刻（阶段超时基准） */
    uint32_t low_fsr_wait_start;        /* LOW 阶段单侧FSR等待开始时刻（0=未在等待） */

    /* ---- 回零状态 ---- */
    uint32_t homing_start_tick;
    bool     homing_backoff;            /* 已在原点，先退开脱离 */
    int64_t  homing_backoff_ref;        /* 退开的参考起始脉冲 */
} CenterCtx_t;

static CenterCtx_t s_ctx;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

static void Ctx_LoadParams(void);
static void Ctx_SaveHomeValid(void);
static void Ctx_LoadHomeValid(void);
static uint16_t Ctx_LoadU16(uint16_t id, uint16_t def);
static uint32_t Ctx_LoadU32(uint16_t id, uint32_t def);

static int64_t Ctx_DistancePulse(void);
static void Ramp_SetTarget(uint32_t target);
static void Ramp_Update(void);
static void Stage_Set(CenterStage_t stage);
static void Fail(CenterErr_t err);

static void Proc_Running(void);
static void Proc_Homing(void);
static void BeginPush(void);

static const char* Ctx_ErrName(CenterErr_t err);
static const char* Ctx_StageName(CenterStage_t st);

/* USER CODE END PFP */

/* Exported functions implementation ------------------------------------------*/

/* ===================== 初始化 / 参数 ===================== */
static uint16_t Ctx_LoadU16(uint16_t id, uint16_t def)
{
    uint16_t v = def;
    if (ParamStorage_Read(id, &v, sizeof(v)) != STORAGE_OK) v = def;
    return v;
}
static uint32_t Ctx_LoadU32(uint16_t id, uint32_t def)
{
    uint32_t v = def;
    if (ParamStorage_Read(id, &v, sizeof(v)) != STORAGE_OK) v = def;
    return v;
}

static void Ctx_LoadParams(void)
{
    s_ctx.freq_high        = Ctx_LoadU16(PARAM_ID_CENTER_FREQ_HIGH, CENTER_FREQ_HIGH_DEFAULT);
    s_ctx.freq_mid         = Ctx_LoadU16(PARAM_ID_CENTER_FREQ_MID,  CENTER_FREQ_MID_DEFAULT);
    s_ctx.freq_low         = Ctx_LoadU16(PARAM_ID_CENTER_FREQ_LOW,  CENTER_FREQ_LOW_DEFAULT);
    s_ctx.max_accel        = Ctx_LoadU16(PARAM_ID_CENTER_MAX_ACCEL, CENTER_MAX_ACCEL_DEFAULT);
    s_ctx.timeout_ms       = Ctx_LoadU16(PARAM_ID_CENTER_TIMEOUT,   CENTER_TIMEOUT_DEFAULT);
    s_ctx.high_timeout_ms  = Ctx_LoadU16(PARAM_ID_CENTER_HIGH_TIMEOUT, CENTER_HIGH_TIMEOUT_DEFAULT);
    s_ctx.mid_timeout_ms   = Ctx_LoadU16(PARAM_ID_CENTER_MID_TIMEOUT,  CENTER_MID_TIMEOUT_DEFAULT);
    s_ctx.max_safe_pulses  = Ctx_LoadU32(PARAM_ID_CENTER_MAX_SAFE_PULSES, CENTER_MAX_SAFE_PULSES_DEFAULT);

    s_ctx.demo_photo_l_mm  = Ctx_LoadU16(PARAM_ID_DEMO_PHOTO_L, DEMO_PHOTO_L_DEFAULT);
    s_ctx.demo_photo_r_mm  = Ctx_LoadU16(PARAM_ID_DEMO_PHOTO_R, DEMO_PHOTO_R_DEFAULT);
    s_ctx.demo_fsr_l_mm    = Ctx_LoadU16(PARAM_ID_DEMO_FSR_L,   DEMO_FSR_L_DEFAULT);
    s_ctx.demo_fsr_r_mm    = Ctx_LoadU16(PARAM_ID_DEMO_FSR_R,   DEMO_FSR_R_DEFAULT);

    s_ctx.direction        = (Ctx_LoadU16(PARAM_ID_CENTER_DIR, 1) != 0) ? 1 : 0;
    Ctx_LoadHomeValid();

    printf("CenterFSM: HIGH=%u MID=%u LOW=%u ACCEL=%u | TIMEOUT H/M/L=%u/%u/%u SAFE=%lu | "
           "DEMO PL/R=%u/%u FSR L/R=%u/%u mm | DIR=%u HOME_VALID=%d\r\n",
           s_ctx.freq_high, s_ctx.freq_mid, s_ctx.freq_low, s_ctx.max_accel,
           s_ctx.high_timeout_ms, s_ctx.mid_timeout_ms, s_ctx.timeout_ms,
           (unsigned long)s_ctx.max_safe_pulses,
           s_ctx.demo_photo_l_mm, s_ctx.demo_photo_r_mm, s_ctx.demo_fsr_l_mm, s_ctx.demo_fsr_r_mm,
           s_ctx.direction, s_ctx.home_valid ? 1 : 0);
}

static void Ctx_SaveHomeValid(void)
{
    uint8_t v = s_ctx.home_valid ? 1 : 0;
    ParamStorage_Write(PARAM_ID_CENTER_HOME_VALID, &v, sizeof(v));
}
static void Ctx_LoadHomeValid(void)
{
    uint8_t v = 0;
    if (ParamStorage_Read(PARAM_ID_CENTER_HOME_VALID, &v, sizeof(v)) == STORAGE_OK)
        s_ctx.home_valid = (v != 0);
    else
        s_ctx.home_valid = false;
}

void CenterFSM_Init(void)
{
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.state = CENTER_STATE_IDLE;
    s_ctx.stage = CENTER_STAGE_NONE;
    s_ctx.err   = CENTER_ERR_NONE;
    Ctx_LoadParams();
}

void CenterFSM_SetDirection(uint8_t dir)
{
    s_ctx.direction = (dir != 0) ? 1 : 0;
    printf("Center: direction set to %u (%s to left limit)\r\n",
           s_ctx.direction, s_ctx.direction ? "DIR HIGH" : "DIR LOW");
}

void CenterFSM_ReloadParams(void)
{
    Ctx_LoadParams();
}

bool CenterFSM_IsHomeValid(void)
{
    return s_ctx.home_valid;
}

void CenterFSM_SetSoftLimitPulses(uint32_t pulses)
{
    s_ctx.soft_limit_pulses = pulses;
}

/* ===================== 传感器抽象 ===================== */
bool CenterFSM_SensorLeftPhoto(void)
{
    if (s_ctx.demo_mode) {
        return Ctx_DistancePulse() >= Alg_MmToPulse(1, s_ctx.demo_photo_l_mm);
    }
#if CENTER_SENSOR_ENABLED
    /* TODO: 接入真实左光电 GPIO，例如 return HAL_GPIO_ReadPin(...) == GPIO_PIN_SET; */
    return false;
#else
    return false;
#endif
}
bool CenterFSM_SensorRightPhoto(void)
{
    if (s_ctx.demo_mode) {
        return Ctx_DistancePulse() >= Alg_MmToPulse(1, s_ctx.demo_photo_r_mm);
    }
#if CENTER_SENSOR_ENABLED
    /* TODO: 接入真实右光电 GPIO */
    return false;
#else
    return false;
#endif
}
bool CenterFSM_SensorLeftFSR(void)
{
    if (s_ctx.demo_mode) {
        return Ctx_DistancePulse() >= Alg_MmToPulse(1, s_ctx.demo_fsr_l_mm);
    }
#if CENTER_SENSOR_ENABLED
    /* TODO: 接入真实左 FSR GPIO */
    return false;
#else
    return false;
#endif
}
bool CenterFSM_SensorRightFSR(void)
{
    if (s_ctx.demo_mode) {
        return Ctx_DistancePulse() >= Alg_MmToPulse(1, s_ctx.demo_fsr_r_mm);
    }
#if CENTER_SENSOR_ENABLED
    /* TODO: 接入真实右 FSR GPIO */
    return false;
#else
    return false;
#endif
}

/* ===================== 工具函数 ===================== */
static int64_t Ctx_DistancePulse(void)
{
    int64_t d = MC_GetHwPos(CENTER_MOTOR_HW) - s_ctx.start_pulse;
    if (d < 0) d = -d;
    return d;
}

static const char* Ctx_ErrName(CenterErr_t err)
{
    switch (err) {
        case CENTER_ERR_NONE:        return "NONE";
        case CENTER_ERR_RIGHT_LIMIT: return "RIGHT_LIMIT";
        case CENTER_ERR_EMPTY_LOAD:  return "EMPTY_LOAD";
        case CENTER_ERR_TIMEOUT:     return "TIMEOUT";
        case CENTER_ERR_ALARM:       return "ALARM";
        case CENTER_ERR_BUSY:        return "BUSY";
        default:                     return "?";
    }
}
static const char* Ctx_StageName(CenterStage_t st)
{
    switch (st) {
        case CENTER_STAGE_NONE:    return "NONE";
        case CENTER_STAGE_OPENING: return "OPENING";
        case CENTER_STAGE_HIGH:    return "HIGH";
        case CENTER_STAGE_MID:     return "MID";
        case CENTER_STAGE_LOW:     return "LOW";
        case CENTER_STAGE_STOP:    return "STOP";
        default:                   return "?";
    }
}

/* ===================== 速度斜坡（梯形加减速） ===================== */
static void Ramp_SetTarget(uint32_t target)
{
    uint32_t cur = s_ctx.current_pps;
    if (target == cur) {
        s_ctx.target_pps = target;
        return;
    }
    s_ctx.target_pps = target;
    s_ctx.ramp_start_pps = cur;
    s_ctx.ramp_start_tick = HAL_GetTick();

    uint32_t diff = (target > cur) ? (target - cur) : (cur - target);
    s_ctx.ramp_time_ms = (uint32_t)(((uint64_t)diff * 1000) / s_ctx.max_accel);
    if (s_ctx.ramp_time_ms < 5) s_ctx.ramp_time_ms = 5;   /* 最小斜坡时间，防止过陡 */
}

static void Ramp_Update(void)
{
    if (s_ctx.current_pps == s_ctx.target_pps) return;

    uint32_t elapsed = HAL_GetTick() - s_ctx.ramp_start_tick;
    float progress = (elapsed >= s_ctx.ramp_time_ms) ? 1.0f
                     : (float)elapsed / (float)s_ctx.ramp_time_ms;
    if (progress >= 1.0f) progress = 1.0f;

    int32_t speed = (int32_t)s_ctx.ramp_start_pps
                  + (int32_t)(((int32_t)s_ctx.target_pps - (int32_t)s_ctx.ramp_start_pps) * progress);
    if (speed < 0) speed = 0;

    s_ctx.current_pps = (uint32_t)speed;
    if (progress >= 1.0f) s_ctx.current_pps = s_ctx.target_pps;

    MC_SetPPS(CENTER_MOTOR_HW, s_ctx.current_pps);
}

/* ===================== 阶段切换 ===================== */
static void Stage_Set(CenterStage_t stage)
{
    if (s_ctx.stage == stage) return;
    s_ctx.stage = stage;
    s_ctx.stage_start_tick = HAL_GetTick();   /* 阶段超时基准：进入本阶段时刻 */

    switch (stage) {
        case CENTER_STAGE_HIGH: Ramp_SetTarget(s_ctx.freq_high); break;
        case CENTER_STAGE_MID:  Ramp_SetTarget(s_ctx.freq_mid);  break;
        case CENTER_STAGE_LOW:  Ramp_SetTarget(s_ctx.freq_low);  break;
        case CENTER_STAGE_STOP: Ramp_SetTarget(0);               break;
        default: break;
    }
    printf("Center: stage -> %s (target %lu PPS)\r\n", Ctx_StageName(stage), (unsigned long)s_ctx.target_pps);
}

/* ===================== 失败处理 ===================== */
static void Fail(CenterErr_t err)
{
    MC_StopPulse(CENTER_MOTOR_HW);
    s_ctx.state = CENTER_STATE_FAILED;
    s_ctx.err   = err;
    s_ctx.current_pps = 0;
    s_ctx.target_pps  = 0;
    s_ctx.demo_pending = false;
    printf("Center: FAILED, err=%s\r\n", Ctx_ErrName(err));
}

/* ===================== 开始推动 ===================== */
static void BeginPush(void)
{
    bool home_dir = (s_ctx.direction != 0);
    bool push_dir = !home_dir;              /* 推出方向 = 回零方向的反方向（向中心合拢） */

    /* 归中每次从张开位(0)起算：统一清零硬件位置，保证 UI 显示的 M1 位置从 0 递增。
     * 覆盖"已在张开位直接 BeginPush"路径（此前未清零会显示遗留累计大数）。 */
    MC_ClearHwPos(CENTER_MOTOR_HW);
    s_ctx.start_pulse = 0;

    /* 起步从低频开始，由斜坡加速到目标（杜绝频率跳变） */
    s_ctx.current_pps = s_ctx.freq_low;

    /* 起始阶段判定（技术方案§5.2：覆盖非理想初始状态） */
    bool fl = CenterFSM_SensorLeftFSR();
    bool fr = CenterFSM_SensorRightFSR();
    bool pl = CenterFSM_SensorLeftPhoto();
    bool pr = CenterFSM_SensorRightPhoto();

    if (fl && fr) {
        /* 双侧FSR已触发 → 已居中，不移动直接完成 */
        s_ctx.state = CENTER_STATE_DONE;
        printf("Center: already centered (both FSR), DONE\r\n");
        return;
    }
    if (pl && pr)       Stage_Set(CENTER_STAGE_LOW);   /* 双侧光电→蠕行 */
    else if (pl || pr)  Stage_Set(CENTER_STAGE_MID);   /* 单侧光电→中速 */
    else                Stage_Set(CENTER_STAGE_HIGH);  /* 无光电→高速 */

    /* 启动电机脉冲输出（推出方向） */
    MC_StartPulse(CENTER_MOTOR_HW, push_dir, s_ctx.current_pps);
    printf("Center: push started (demo=%d), push_dir=%s, stage=%s, target=%lu PPS\r\n",
           s_ctx.demo_mode ? 1 : 0, push_dir ? "FWD" : "BWD",
           Ctx_StageName(s_ctx.stage), (unsigned long)s_ctx.target_pps);
}

/* ===================== 归中运行处理 ===================== */
static void Proc_Running(void)
{
    MotorHwHandle_t* hw = MC_GetHwStatus(CENTER_MOTOR_HW);

    /* 0. 前置张开阶段：归中前先回到左限位（张开位），保证多次降落流程自洽 */
    if (s_ctx.stage == CENTER_STAGE_OPENING) {
        /* 外部停止检测 */
        if (hw->state == MOTOR_HW_STOP) {
            printf("Center: M1 stopped externally, back to IDLE\r\n");
            s_ctx.state = CENTER_STATE_IDLE;
            s_ctx.current_pps = 0;
            s_ctx.target_pps  = 0;
            return;
        }
        if (SensorDetect_IsMotorAlarm(CENTER_MOTOR_HW)) { Fail(CENTER_ERR_ALARM); return; }
        /* 方向错误时避免盲目冲到右限位超时：立即报 RIGHT_LIMIT 便于诊断 */
        if (SensorDetect_IsHomeRightLimit())            { Fail(CENTER_ERR_RIGHT_LIMIT); return; }
        /* 到达左限位 → 张开完成，进入四段推动 */
        if (SensorDetect_IsHomeFound()) {
            MC_StopPulse(CENTER_MOTOR_HW);
            MC_ClearHwPos(CENTER_MOTOR_HW);
            s_ctx.start_pulse = 0;
            BeginPush();
            return;
        }
        /* 张开超时 */
        if (HAL_GetTick() - s_ctx.opening_start_tick > CENTER_HOME_TIMEOUT_MS) {
            Fail(CENTER_ERR_TIMEOUT);
            return;
        }
        return;
    }

    bool fl = CenterFSM_SensorLeftFSR();
    bool fr = CenterFSM_SensorRightFSR();

    /* 1. 外部停止检测：被 Alg_StopAll/急停等外部停止 M1（非本模块软停） */
    if (s_ctx.target_pps != 0 && hw->state == MOTOR_HW_STOP) {
        printf("Center: M1 stopped externally, back to IDLE\r\n");
        s_ctx.state = CENTER_STATE_IDLE;
        s_ctx.current_pps = 0;
        s_ctx.target_pps  = 0;
        return;
    }

    /* 2. 电机报警 */
    if (SensorDetect_IsMotorAlarm(CENTER_MOTOR_HW)) { Fail(CENTER_ERR_ALARM); return; }

    /* 3. 右限位触发（归中失败） */
    if (SensorDetect_IsHomeRightLimit()) { Fail(CENTER_ERR_RIGHT_LIMIT); return; }

    /* 4. 空载/软限位保护：推进距离达上限且双侧FSR均未触发 */
    if (Ctx_DistancePulse() >= s_ctx.max_safe_pulses) {
        if (!fl && !fr) { Fail(CENTER_ERR_EMPTY_LOAD); return; }
    }
    if (s_ctx.soft_limit_pulses > 0 && Ctx_DistancePulse() >= s_ctx.soft_limit_pulses) {
        if (!fl && !fr) { Fail(CENTER_ERR_EMPTY_LOAD); return; }
    }

    /* 5. 阶段超时（每阶段独立）：HIGH/MID 停留超时 + LOW 单侧FSR等待超时（偏载报警） */
    if (s_ctx.stage == CENTER_STAGE_HIGH &&
        HAL_GetTick() - s_ctx.stage_start_tick > s_ctx.high_timeout_ms) { Fail(CENTER_ERR_TIMEOUT); return; }
    if (s_ctx.stage == CENTER_STAGE_MID &&
        HAL_GetTick() - s_ctx.stage_start_tick > s_ctx.mid_timeout_ms) { Fail(CENTER_ERR_TIMEOUT); return; }
    if (s_ctx.stage == CENTER_STAGE_LOW && (fl || fr)) {
        if (s_ctx.low_fsr_wait_start == 0) s_ctx.low_fsr_wait_start = HAL_GetTick();
        if (HAL_GetTick() - s_ctx.low_fsr_wait_start > s_ctx.timeout_ms) { Fail(CENTER_ERR_TIMEOUT); return; }
    } else {
        s_ctx.low_fsr_wait_start = 0;
    }

    /* 7. 四段状态机切换（目标速度） */
    bool pl = CenterFSM_SensorLeftPhoto();
    bool pr = CenterFSM_SensorRightPhoto();

    if (fl && fr) {
        /* 双侧FSR同时触发 = 唯一正常停机判据 */
        Stage_Set(CENTER_STAGE_STOP);
    } else {
        switch (s_ctx.stage) {
            case CENTER_STAGE_HIGH:
                if (fl || fr)                       Stage_Set(CENTER_STAGE_LOW);  /* 压力优先于光电 */
                else if (pl && pr)                  Stage_Set(CENTER_STAGE_LOW);  /* 双侧光电→跳过中速 */
                else if (pl || pr)                  Stage_Set(CENTER_STAGE_MID);  /* 单侧光电→中速 */
                break;
            case CENTER_STAGE_MID:
                if (fl || fr)                       Stage_Set(CENTER_STAGE_LOW);
                else if (pl && pr)                  Stage_Set(CENTER_STAGE_LOW);
                break;
            case CENTER_STAGE_LOW:
                /* 单侧FSR保持LOW继续前进，等待另一侧；双侧FSR在上方已处理 */
                break;
            default:
                break;
        }
    }

    /* 8. 速度斜坡更新 */
    Ramp_Update();

    /* 9. 停机完成：目标0且实际速度归零 → DONE（释放：停止脉冲，保持驱动状态不变） */
    if (s_ctx.stage == CENTER_STAGE_STOP && s_ctx.current_pps == 0) {
        MC_StopPulse(CENTER_MOTOR_HW);
        s_ctx.state = CENTER_STATE_DONE;
        printf("Center: DONE, distance=%ld pulses\r\n", (long)Ctx_DistancePulse());
        return;
    }
}

/* ===================== 回零处理 ===================== */
static void Proc_Homing(void)
{
    /* 电机报警 */
    if (SensorDetect_IsMotorAlarm(CENTER_MOTOR_HW)) {
        MC_StopPulse(CENTER_MOTOR_HW);
        s_ctx.state = CENTER_STATE_FAILED;
        s_ctx.err   = CENTER_ERR_ALARM;
        s_ctx.demo_pending = false;
        printf("Center: find_home FAILED, M1 alarm\r\n");
        return;
    }

    /* 已在原点：先退开脱离限位再搜索 */
    if (s_ctx.homing_backoff) {
        int64_t d = MC_GetHwPos(CENTER_MOTOR_HW) - s_ctx.homing_backoff_ref;
        if (d < 0) d = -d;
        if (d >= (int64_t)Alg_MmToPulse(1, CENTER_HOME_BACKOFF_MM)) {
            MC_StopPulse(CENTER_MOTOR_HW);
            s_ctx.homing_backoff = false;
            bool home_dir = (s_ctx.direction != 0);
            s_ctx.current_pps = CENTER_HOME_SPEED_PPS;
            s_ctx.target_pps  = CENTER_HOME_SPEED_PPS;
            MC_StartPulse(CENTER_MOTOR_HW, home_dir, CENTER_HOME_SPEED_PPS);
            printf("Center: find_home backoff done, searching home\r\n");
        }
        return;
    }

    /* 左限位触发 → 回零完成 */
    if (SensorDetect_IsHomeFound()) {
        MC_StopPulse(CENTER_MOTOR_HW);
        MC_ClearHwPos(CENTER_MOTOR_HW);
        s_ctx.start_pulse = 0;
        s_ctx.home_valid = true;
        Ctx_SaveHomeValid();
        s_ctx.current_pps = 0;
        s_ctx.target_pps  = 0;
        s_ctx.state = CENTER_STATE_IDLE;
        printf("Center: find_home DONE, origin=0, Home_Valid=1\r\n");

        /* 若为演示自动前置回零，回零完成后自动启动演示 */
        if (s_ctx.demo_pending) {
            s_ctx.demo_pending = false;
            printf("Center: auto-start demo after home\r\n");
            CenterFSM_Start(true);
        }
        return;
    }

    /* 右限位先触发 → 回零失败 */
    if (SensorDetect_IsHomeRightLimit()) {
        MC_StopPulse(CENTER_MOTOR_HW);
        s_ctx.state = CENTER_STATE_FAILED;
        s_ctx.err   = CENTER_ERR_RIGHT_LIMIT;
        s_ctx.demo_pending = false;
        printf("Center: find_home FAILED, right limit hit\r\n");
        return;
    }

    /* 回零超时 */
    if (HAL_GetTick() - s_ctx.homing_start_tick > CENTER_HOME_TIMEOUT_MS) {
        MC_StopPulse(CENTER_MOTOR_HW);
        s_ctx.state = CENTER_STATE_FAILED;
        s_ctx.err   = CENTER_ERR_TIMEOUT;
        s_ctx.demo_pending = false;
        printf("Center: find_home TIMEOUT\r\n");
        return;
    }
}

/* ===================== 对外接口 ===================== */
void CenterFSM_Process(void)
{
    if (s_ctx.state == CENTER_STATE_RUNNING) {
        Proc_Running();
        /* 同步 M1 位置/速度到算法层 axis0，供 UI 主页与 status 实时显示 */
        Alg_SetAxisPosition(0, MC_GetHwPos(CENTER_MOTOR_HW));
        Alg_SetAxisSpeed(0, s_ctx.current_pps);
    } else if (s_ctx.state == CENTER_STATE_HOMING) {
        Proc_Homing();
        Alg_SetAxisPosition(0, MC_GetHwPos(CENTER_MOTOR_HW));
        Alg_SetAxisSpeed(0, s_ctx.current_pps);
    }
}

void CenterFSM_FindHome(void)
{
    if (s_ctx.state == CENTER_STATE_RUNNING || s_ctx.state == CENTER_STATE_HOMING) {
        printf("Center: busy, cannot find_home\r\n");
        return;
    }
    if (SensorDetect_IsMotorAlarm(CENTER_MOTOR_HW)) {
        printf("Center: M1 alarm, cannot find_home\r\n");
        return;
    }

    s_ctx.state = CENTER_STATE_HOMING;
    s_ctx.err   = CENTER_ERR_NONE;
    s_ctx.demo_mode = false;
    s_ctx.homing_start_tick = HAL_GetTick();
    s_ctx.current_pps = CENTER_HOME_SPEED_PPS;
    s_ctx.target_pps  = CENTER_HOME_SPEED_PPS;

    bool home_dir = (s_ctx.direction != 0);
    if (SensorDetect_IsHomeFound()) {
        /* 已贴左限位：先反向退开脱离 */
        s_ctx.homing_backoff = true;
        s_ctx.homing_backoff_ref = MC_GetHwPos(CENTER_MOTOR_HW);
        MC_StartPulse(CENTER_MOTOR_HW, !home_dir, CENTER_HOME_SPEED_PPS);
        printf("Center: find_home start (backoff %dmm from left limit)\r\n", CENTER_HOME_BACKOFF_MM);
    } else {
        s_ctx.homing_backoff = false;
        MC_StartPulse(CENTER_MOTOR_HW, home_dir, CENTER_HOME_SPEED_PPS);
        printf("Center: find_home start, dir=%s\r\n", home_dir ? "FWD" : "BWD");
    }
}

void CenterFSM_MarkHomed(void)
{
    s_ctx.home_valid = true;
    s_ctx.start_pulse = 0;
    MC_ClearHwPos(CENTER_MOTOR_HW);
    Ctx_SaveHomeValid();
    printf("Center: MarkHomed, Home_Valid=1 (boot homing sync)\r\n");
}

void CenterFSM_DemoAutoHome(void)
{
    if (s_ctx.state == CENTER_STATE_RUNNING || s_ctx.state == CENTER_STATE_HOMING) {
        printf("Center: busy, cannot start demo\r\n");
        return;
    }
    if (s_ctx.home_valid) {
        CenterFSM_Start(true);   /* 已回零，直接演示 */
        return;
    }
    s_ctx.demo_pending = true;
    CenterFSM_FindHome();
    printf("Center: demo auto-home started, will auto-start demo after homing\r\n");
}

bool CenterFSM_Start(bool demo)
{
    if (s_ctx.state == CENTER_STATE_RUNNING || s_ctx.state == CENTER_STATE_HOMING) {
        printf("Center: busy, cannot start\r\n");
        return false;
    }
    if (!s_ctx.home_valid) {
        printf("Center: not homed, please run find_home first\r\n");
        return false;
    }
    if (SensorDetect_IsMotorAlarm(CENTER_MOTOR_HW)) {
        printf("Center: M1 alarm, cannot start\r\n");
        return false;
    }

    s_ctx.demo_mode = demo;
    s_ctx.state = CENTER_STATE_RUNNING;
    s_ctx.err   = CENTER_ERR_NONE;
    s_ctx.stage = CENTER_STAGE_NONE;
    s_ctx.low_fsr_wait_start = 0;
    s_ctx.start_pulse = MC_GetHwPos(CENTER_MOTOR_HW);
    s_ctx.run_start_tick = HAL_GetTick();

#if !CENTER_SENSOR_ENABLED
    if (!demo) {
        printf("Center: WARNING sensors disabled (CENTER_SENSOR_ENABLED=0), "
               "will stop only via safety limits\r\n");
    }
#endif

    /* 前置张开：若不在左限位（张开位），先回到张开位再推动（用 OPENING 速度，覆盖远距离），
     * 保证多次降落流程自洽（旧实现每次先回零再推出） */
    if (!SensorDetect_IsHomeFound()) {
        s_ctx.stage = CENTER_STAGE_OPENING;
        s_ctx.current_pps = CENTER_OPENING_SPEED_PPS;
        s_ctx.target_pps  = CENTER_OPENING_SPEED_PPS;
        s_ctx.opening_start_tick = HAL_GetTick();
        bool home_dir = (s_ctx.direction != 0);
        MC_StartPulse(CENTER_MOTOR_HW, home_dir, CENTER_OPENING_SPEED_PPS);
        printf("Center: opening to home first, dir=%s\r\n", home_dir ? "FWD" : "BWD");
        return true;
    }

    /* 已在张开位，直接开始推动 */
    BeginPush();
    return true;
}

void CenterFSM_Stop(void)
{
    if (s_ctx.state == CENTER_STATE_RUNNING || s_ctx.state == CENTER_STATE_HOMING) {
        MC_StopPulse(CENTER_MOTOR_HW);
        s_ctx.state = CENTER_STATE_IDLE;
        s_ctx.stage = CENTER_STAGE_NONE;
        s_ctx.current_pps = 0;
        s_ctx.target_pps  = 0;
        s_ctx.demo_pending = false;
        printf("Center: stopped\r\n");
    }
}

CenterState_t CenterFSM_GetState(void) { return s_ctx.state; }
CenterErr_t   CenterFSM_GetError(void) { return s_ctx.err; }
CenterStage_t CenterFSM_GetStage(void) { return s_ctx.stage; }
uint32_t      CenterFSM_GetCurrentSpeed(void) { return s_ctx.current_pps; }
int64_t       CenterFSM_GetDistancePulse(void) { return Ctx_DistancePulse(); }
