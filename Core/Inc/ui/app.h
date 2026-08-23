#ifndef UI_APP_H
#define UI_APP_H

#include "ui/page.h"
#include <stdint.h>
#include <stdbool.h>

/* ==================== 系统参数模型（沿用原 ui.h 的 SystemParams_t） ==================== */
typedef struct {
    uint16_t center_distance;      /* 归中行程 (mm) */
    uint16_t door_speed;           /* 开门速度 (PPS) */
    uint16_t door_close_speed;     /* 关门速度 (PPS) */
    uint16_t acceleration;         /* 加减速度 (PPS/s) */
    uint16_t door_open_pos;        /* 开门到位位置 (mm) */
    uint16_t center_push_speed;    /* 归中推出速度 (PPS) */
    uint16_t home_search_speed;    /* 归中回零速度 (PPS) */
    uint16_t center_direction;     /* 归中推出方向 (0=反向推出, 1=正向推出) */
    uint16_t motor1_max_speed;     /* M1 最大速度 (PPS) */
    uint16_t motor2_max_speed;     /* M2 最大速度 (PPS) */
    uint16_t motor3_max_speed;     /* M3 最大速度 (PPS) */
} SystemParams_t;

#define UI_PARAM_COUNT  11

/* ==================== 页面 ID ==================== */
typedef uint8_t AppPageId_t;
enum {
    APP_PAGE_HOME = 0,      /* 主监控 */
    APP_PAGE_PARAM,         /* 参数调整 */
    APP_PAGE_FAULT,         /* 故障诊断 */
    APP_PAGE_GPIO_IN,       /* GPIO 输入 */
    APP_PAGE_GPIO_OUT,      /* GPIO 输出 */
    APP_PAGE_FLOW,          /* 起降流程展示（新增） */
    APP_PAGE_COUNT
};

/* ==================== 主应用接口 ==================== */
void App_Init(void);
void App_RegisterPage(AppPageId_t id, PageBase_t *page);
PageBase_t* App_GetPage(AppPageId_t id);
void App_SwitchTo(AppPageId_t id);           /* 平级切换页面 */
void App_DispatchInput(const InputEvent_t *evt);

/* 刷新策略：变化触发 + KEY4 手动（不做局部脏矩形刷新，避免花屏/撕裂） */
void App_RequestRefresh(void);               /* 标记需要刷新（状态/数据变化时调用） */
void App_Refresh(void);                      /* 主循环调用：有请求则整页重绘 */

/* 系统参数模型 */
SystemParams_t* App_GetParams(void);
void App_LoadParams(void);                   /* 从 FSM/EEPROM 加载到参数模型 */

#endif /* UI_APP_H */
