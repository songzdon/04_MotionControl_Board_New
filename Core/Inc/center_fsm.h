/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    center_fsm.h
  * @brief   归中电机(M1)自适应居中推动状态机
  *
  *          基于《自适应居中推动系统技术方案》实现：
  *          - 四段式（高速接近→中速推动→极低速蠕行→停机释放），
  *            状态机仅切换"目标速度"，算法层按 MAX_ACCEL 梯形加减速平滑过渡
  *          - 唯一停机判据：双侧 FSR 同时触发（未接 FSR/光电时用演示模式模拟）
  *          - 独立 Find_Home 回零 + 原点有效标志(Home_Valid)持久化作归中门禁
  *          - 方向设置：center_direction 定义走向左限位的 DIR 电平（接线反转
  *            只改该参数，无需改代码）
  *          - 安全保护：右限位 / 空载(MAX_SAFE_PULSES) / 阶段超时 / 电机报警
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __CENTER_FSM_H__
#define __CENTER_FSM_H__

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

/* 归中对外状态 */
typedef enum {
    CENTER_STATE_IDLE = 0,   /* 空闲待机 */
    CENTER_STATE_HOMING,     /* 回零中（find_home） */
    CENTER_STATE_RUNNING,    /* 归中运行中（四段流程） */
    CENTER_STATE_DONE,       /* 归中完成（双侧FSR停机） */
    CENTER_STATE_FAILED      /* 归中失败 */
} CenterState_t;

/* 归中失败原因 */
typedef enum {
    CENTER_ERR_NONE = 0,
    CENTER_ERR_RIGHT_LIMIT,  /* 右限位触发（归中/回零失败） */
    CENTER_ERR_EMPTY_LOAD,   /* 空载：推进距离达上限且双侧FSR均未触发 */
    CENTER_ERR_TIMEOUT,      /* 阶段超时（单侧FSR久等另一侧 / 回零超时） */
    CENTER_ERR_ALARM,        /* 电机报警 */
    CENTER_ERR_BUSY          /* 调用时忙碌/非法 */
} CenterErr_t;

/* 四段速度阶段（状态显示/调试） */
typedef enum {
    CENTER_STAGE_NONE = 0,   /* 未启动 */
    CENTER_STAGE_OPENING,    /* 前置张开：归中前回到左限位（张开位） */
    CENTER_STAGE_HIGH,       /* 高速接近 */
    CENTER_STAGE_MID,        /* 中速推动 */
    CENTER_STAGE_LOW,        /* 极低速蠕行 */
    CENTER_STAGE_STOP        /* 停机释放 */
} CenterStage_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* 归中传感器功能开关：FSR/光电硬件未接线时置 0（默认），
 * 此时传感器读接口恒返回 false，归中仅靠安全上限兜底；硬件到位后置 1 并接入真实读取 */
#ifndef CENTER_SENSOR_ENABLED
#define CENTER_SENSOR_ENABLED 0
#endif

/* 归中电机硬件轴号（M1） */
#define CENTER_MOTOR_HW   1U

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
/* USER CODE BEGIN EFP */

/**
 * @brief  初始化归中状态机（加载参数、原点标志、方向），应在 DroneDoorFSM_Init 之前调用
 * @retval None
 */
void CenterFSM_Init(void);

/**
 * @brief  周期处理函数（主循环调用，10ms 节拍）
 * @retval None
 */
void CenterFSM_Process(void);

/**
 * @brief  启动回零（Find_Home）：极低速向左限位移动，触发后设原点0并持久化 Home_Valid
 * @retval None
 */
void CenterFSM_FindHome(void);

/**
 * @brief  外部回零完成同步（上电 HOMING 完成 M1 回零后调用）：
 *         置 Home_Valid=1 并持久化、清 M1 硬件脉冲为原点
 * @retval None
 */
void CenterFSM_MarkHomed(void);

/**
 * @brief  演示指令自动前置回零：未回零时先回零，回零完成后自动启动演示归中
 * @retval None
 */
void CenterFSM_DemoAutoHome(void);

/**
 * @brief  启动归中任务（四段式）
 * @param  demo: true=演示模式（用虚拟位置参数模拟 FSR/光电触发，机巢须空载）
 * @retval true=已启动, false=拒绝（未回零/忙碌/报警）
 */
bool CenterFSM_Start(bool demo);

/**
 * @brief  停止归中/回零（软停，回到空闲态）
 * @retval None
 */
void CenterFSM_Stop(void);

/**
 * @brief  设置归中安全上限软限位（脉冲数；0=不启用，仅用 MAX_SAFE_PULSES）
 * @param  pulses 软限位脉冲数
 * @retval None
 */
void CenterFSM_SetSoftLimitPulses(uint32_t pulses);

/**
 * @brief  原点门禁：是否已回零（Home_Valid）
 * @retval true=已回零可归中
 */
bool CenterFSM_IsHomeValid(void);

/**
 * @brief  设置归中方向：dir!=0 表示当前 DIR 高电平走向左限位（张开/回零方向）
 * @param  dir 方向值（0/1）
 * @retval None
 */
void CenterFSM_SetDirection(uint8_t dir);

/**
 * @brief  重新加载归中参数（param_set/param_reset 修改 Flash 后调用，使其立即生效）
 * @note   从参数存储重新读取 Center_Freq、Timeout、Max_Safe_Pulses、Demo、Dir、Home_Valid 等参数
 * @retval None
 */
void CenterFSM_ReloadParams(void);

/**
 * @brief  获取归中状态
 * @retval CenterState_t
 */
CenterState_t CenterFSM_GetState(void);

/**
 * @brief  获取归中失败原因
 * @retval CenterErr_t
 */
CenterErr_t CenterFSM_GetError(void);

/**
 * @brief  获取当前速度阶段
 * @retval CenterStage_t
 */
CenterStage_t CenterFSM_GetStage(void);

/**
 * @brief  获取当前实际速度（PPS）
 * @retval 速度值
 */
uint32_t CenterFSM_GetCurrentSpeed(void);

/**
 * @brief  获取距原点距离（脉冲，取绝对值）
 * @retval 距离脉冲数
 */
int64_t CenterFSM_GetDistancePulse(void);

/* ---- 传感器抽象（占位）：硬件接线后在此接入真实 GPIO 读取 ---- */
bool CenterFSM_SensorLeftPhoto(void);
bool CenterFSM_SensorRightPhoto(void);
bool CenterFSM_SensorLeftFSR(void);
bool CenterFSM_SensorRightFSR(void);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /* __CENTER_FSM_H__ */
