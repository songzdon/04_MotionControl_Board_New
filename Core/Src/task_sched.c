/**
  ******************************************************************************
  * @file    task_sched.c
  * @brief   轻量周期任务调度器实现
  *          集中式调度表：主循环统一按周期分时执行任务
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "task_sched.h"
#include "stm32f4xx_hal.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/
static SchedTask_t s_tasks[TASK_SCHED_MAX_TASKS];
static uint8_t      s_task_count = 0;

/* Exported functions implementation ------------------------------------------*/

void TaskSched_Init(void)
{
    memset(s_tasks, 0, sizeof(s_tasks));
    s_task_count = 0;
}

int TaskSched_Register(void (*func)(void), uint32_t period_ms)
{
    if (func == NULL || period_ms == 0U) return -1;
    if (s_task_count >= TASK_SCHED_MAX_TASKS) return -1;

    SchedTask_t* t = &s_tasks[s_task_count];
    t->func      = func;
    t->period_ms = period_ms;
    t->last_run  = HAL_GetTick();   /* 注册时刻为基准，避免首周期立即触发 */
    t->enabled   = true;
    return (int)s_task_count++;
}

void TaskSched_Run(void)
{
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < s_task_count; i++)
    {
        SchedTask_t* t = &s_tasks[i];
        if (!t->enabled || t->func == NULL) continue;

        if ((now - t->last_run) >= t->period_ms)
        {
            t->last_run = now;
            t->func();
        }
    }
}
