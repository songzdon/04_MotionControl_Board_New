#include "ui/app.h"
#include "ui/theme.h"
#include "ui/page_main.h"
#include "ui/page_param.h"
#include "ui/page_gpio.h"
#include "ui/page_flow.h"
#include "ui/ui_popup.h"
#include "drone_door_fsm.h"
#include <string.h>
#include <stdio.h>

/* 页面注册表 */
static PageBase_t *s_registry[APP_PAGE_COUNT];
static AppPageId_t s_current = APP_PAGE_HOME;
static bool s_inited = false;
static bool s_dirty = false;          /* 需要整页重绘 */

/* 系统参数模型 */
static SystemParams_t s_params;

static PageBase_t* current(void)
{
    return s_registry[s_current];
}

void App_RegisterPage(AppPageId_t id, PageBase_t *page)
{
    if (id >= APP_PAGE_COUNT || page == NULL) return;
    page->id = id;
    s_registry[id] = page;
}

PageBase_t* App_GetPage(AppPageId_t id)
{
    if (id >= APP_PAGE_COUNT) return NULL;
    return s_registry[id];
}

/* 请求刷新（状态/数据变化、按键操作、KEY4 手动） */
void App_RequestRefresh(void)
{
    s_dirty = true;
}

/* 平级切换页面 */
void App_SwitchTo(AppPageId_t id)
{
    if (id >= APP_PAGE_COUNT || id == s_current) return;
    PageBase_t *old = current();
    PageBase_t *nw  = s_registry[id];

    if (old) { old->active = false; if (old->ops->hide) old->ops->hide(old); }
    s_current = id;
    if (nw) {
        nw->active = true;
        if (nw->ops->show) nw->ops->show(nw);
    }
    App_RequestRefresh();
}

/* 输入统一入口：KEY0 全局切页，其余交给当前页 */
void App_DispatchInput(const InputEvent_t *evt)
{
    if (evt == NULL) return;
    if (evt->type != INPUT_EVT_KEY_PRESS) return;

    // 先让弹窗系统处理输入
    extern bool UI_Popup_HandleInput(uint8_t key_id);
    if (UI_Popup_HandleInput(evt->key_id)) {
        App_RequestRefresh(); // 弹窗已处理，刷新显示
        return;
    }

    if (evt->key_id == 0) {
        AppPageId_t next = (AppPageId_t)((s_current + 1) % APP_PAGE_COUNT);
        App_SwitchTo(next);
        return;
    }

    PageBase_t *pg = current();
    if (pg && pg->ops->input) {
        if (pg->ops->input(pg, evt)) {
            App_RequestRefresh();
        }
    }
}

/* 刷新策略：变化触发 + KEY4 手动，整页重绘（不做局部脏矩形，避免花屏/撕裂） */
void App_Refresh(void)
{
    if (!s_inited) return;

    /* 状态变化检测：FSM 状态变化 → 请求刷新（低频自动） */
    static SystemState_t last_state = (SystemState_t)0xFF;
    SystemState_t st = DroneDoorFSM_GetCurrentState();
    if (st != last_state) {
        last_state = st;
        s_dirty = true;
    }

    /* 当前页数据刷新（页面内部做变化检测，返回是否有变化）
     * 页面文本更新会标记失效区，仅在真正有变化时才调用 lv_timer_handler 重绘，
     * 避免无变化时频繁渲染阻塞传感器轮询等实时任务 */
    bool changed = false;
    PageBase_t *pg = current();
    if (pg && pg->active && pg->ops->refresh) {
        changed = pg->ops->refresh(pg);
    }

    /* 整页重绘（状态变化/按键）或局部重绘（页面数据变化） */
    if (pg && pg->root && (s_dirty || changed)) {
        if (s_dirty) {
            s_dirty = false;
            lv_obj_invalidate(pg->root);
        }
        lv_timer_handler();
    }
    
    /* 弹窗系统任务处理 */
    extern void UI_Popup_Task(void);
    UI_Popup_Task();
}

/* 系统参数模型 */
SystemParams_t* App_GetParams(void)
{
    return &s_params;
}

void App_LoadParams(void)
{
    uint16_t dist, open_spd, close_spd, accel, open_pos, push_spd, home_spd;
    uint16_t m1max, m2max, m3max;
    DroneDoorFSM_GetMotionParams(&dist, &open_spd, &close_spd, &accel, &open_pos, &push_spd, &home_spd);
    DroneDoorFSM_GetAxisMaxSpeeds(&m1max, &m2max, &m3max);

    s_params.center_distance  = dist;
    s_params.door_speed       = open_spd;
    s_params.door_close_speed = close_spd;
    s_params.acceleration     = accel;
    s_params.door_open_pos    = open_pos;
    s_params.center_push_speed = push_spd;
    s_params.home_search_speed = home_spd;
    s_params.center_direction = DroneDoorFSM_GetCenterDirection();
    s_params.motor1_max_speed = m1max;
    s_params.motor2_max_speed = m2max;
    s_params.motor3_max_speed = m3max;
}

void App_Init(void)
{
    if (s_inited) return;
    memset(s_registry, 0, sizeof(s_registry));
    s_current = APP_PAGE_HOME;

    /* 各页面自注册 */
    PageMain_Register();
    PageParam_Register();
    PageGpio_Register();
    PageFlow_Register();

    /* 一次性构建所有页面对象树 */
    for (int i = 0; i < APP_PAGE_COUNT; i++) {
        if (s_registry[i] && s_registry[i]->ops->create) {
            s_registry[i]->ops->create(s_registry[i]);
        }
    }

    PageBase_t *pg = current();
    if (pg) { pg->active = true; if (pg->ops->show) pg->ops->show(pg); }

    s_inited = true;
    s_dirty = true;
    printf("UI App initialized\r\n");
}
