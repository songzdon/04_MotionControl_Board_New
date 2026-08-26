/**
  ******************************************************************************
  * @file    task_sched.h
  * @brief   轻量周期任务调度器
  *          集中式调度表：主循环统一按周期分时执行任务，消除各函数内部散落的
  *          时间门（if(now-last > period)）。实时任务（每周期必须执行）不进
  *          本表，直接在 while(1) 中调用。
  *
  *          设计说明：
  *          - 纯 C99，仅依赖 HAL_GetTick 提供时基，可移植
  *          - 任务表静态数组，容量 TASK_SCHED_MAX_TASKS，运行期注册
  *          - 固定周期，不支持动态修改（需要改周期就改注册表）
  ******************************************************************************
  */
#ifndef TASK_SCHED_H
#define TASK_SCHED_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>

/* Exported types ------------------------------------------------------------*/
/** 周期任务条目 */
typedef struct {
    void (*func)(void);      /* 任务函数指针 */
    uint32_t period_ms;      /* 周期 (ms) */
    uint32_t last_run;       /* 上次运行时刻 (ms) */
    bool     enabled;        /* 使能标志 */
} SchedTask_t;

/* Exported constants --------------------------------------------------------*/
#define TASK_SCHED_MAX_TASKS   16U   /* 最大任务数 */

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief  初始化调度器（清空任务表），须在注册前调用
 */
void TaskSched_Init(void);

/**
 * @brief  注册一个周期任务
 * @param  func      任务函数（不可为 NULL）
 * @param  period_ms 周期（ms，须 > 0）
 * @retval >=0 任务下标；-1 注册失败（表满/参数非法）
 */
int TaskSched_Register(void (*func)(void), uint32_t period_ms);

/**
 * @brief  调度器主处理：遍历任务表，按周期执行到期任务
 * @note   应在主循环中调用（每周期调用一次即可）
 */
void TaskSched_Run(void);

#ifdef __cplusplus
}
#endif

#endif /* TASK_SCHED_H */
