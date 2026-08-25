#include "ui/page_flow.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "drone_door_fsm.h"
#include "motion_alg.h"
#include "system_control.h"
#include <stdio.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
#define FLOW_MAX_STEPS  5

/* 步骤状态 */
typedef enum {
    STEP_PENDING = 0,   /* 未完成（灰） */
    STEP_DONE,          /* 已完成（绿） */
    STEP_RUN,           /* 执行中（黄） */
    STEP_WAIT           /* 等待进入下一步（蓝，可按键） */
} StepState_t;

typedef struct {
    uint8_t flow_sel;            /* 0=LANDING, 1=TAKEOFF */
    lv_obj_t *title[2];          /* 两流程标题 */
    lv_obj_t *led[2][FLOW_MAX_STEPS];
    lv_obj_t *lbl[2][FLOW_MAX_STEPS];
    lv_obj_t *hint_next;         /* 提示当前可执行动作 */
} FlowPriv_t;

static FlowPriv_t* priv_of(PageBase_t *self) { return (FlowPriv_t*)self->priv; }

/* 当前有效流程：业务流程中以 FSM 真实 flow_type 为准（兼容 CAN/串口启动），IDLE 用 UI 选择 */
static uint8_t effective_flow(FlowPriv_t *p)
{
    FSM_Context_t *c = FSM_GetContext();
    if (c->flow_type == FLOW_TYPE_TAKEOFF) return 1;
    if (c->flow_type == FLOW_TYPE_LANDING) return 0;
    return p->flow_sel;
}

/* 步骤名称 */
static const char* const g_landing_names[FLOW_MAX_STEPS] = {
    "Open Door", "Wait Cmd", "Centering", "Wait Ack", "Close Door"
};
static const char* const g_takeoff_names[FLOW_MAX_STEPS] = {
    "Open Door", "Wait Ack", "Close Door", "", ""
};

static lv_color_t step_color(StepState_t s)
{
    switch (s) {
        case STEP_DONE:  return COLOR_GREEN;
        case STEP_RUN:   return COLOR_YELLOW;
        case STEP_WAIT:  return COLOR_BLUE;
        default:         return COLOR_DIM;
    }
}

/* ==================== 步骤状态映射 ==================== */
/* 根据 FSM 状态计算 LANDING / TAKEOFF 各步骤状态 */
static void flow_apply(FlowPriv_t *p)
{
    SystemState_t st = DroneDoorFSM_GetCurrentState();
    StepState_t l[FLOW_MAX_STEPS] = { STEP_PENDING };
    StepState_t t[FLOW_MAX_STEPS] = { STEP_PENDING };
    const char *hint = "";

    switch (st) {
        case SYS_STATE_DOOR_OPENING:
            l[0] = STEP_RUN; t[0] = STEP_RUN;
            hint = "Opening doors...";
            break;
        case SYS_STATE_DOOR_OPEN_WAIT:
            /* 按 FSM 真实流程类型区分等待目标（避免与 CAN/串口启动的流程不一致） */
            l[0] = STEP_DONE; t[0] = STEP_DONE;
            if (effective_flow(p) == 0) { l[1] = STEP_WAIT; hint = "Press KEY2: send home cmd"; }
            else                        { t[1] = STEP_WAIT; hint = "Press KEY2: send takeoff ack"; }
            break;
        case SYS_STATE_HOME_CENTERING:
            l[0] = STEP_DONE; l[1] = STEP_DONE; l[2] = STEP_RUN;
            hint = "Centering...";
            break;
        case SYS_STATE_HOME_ACK_WAIT:
            l[0] = STEP_DONE; l[1] = STEP_DONE; l[2] = STEP_DONE; l[3] = STEP_WAIT;
            hint = "Press KEY2: send home ack";
            break;
        case SYS_STATE_HOME_FAILED_WAIT:
            l[0] = STEP_DONE; l[1] = STEP_DONE; l[2] = STEP_WAIT;
            hint = "Home failed, KEY2 retry / use close";
            break;
        case SYS_STATE_DOOR_CLOSING:
            l[0] = STEP_DONE; l[1] = STEP_DONE; l[2] = STEP_DONE; l[3] = STEP_DONE; l[4] = STEP_RUN;
            t[0] = STEP_DONE; t[1] = STEP_DONE; t[2] = STEP_RUN;
            hint = "Closing doors...";
            break;
        default:
            /* IDLE 且未回零：提示先完成上电回零才能执行业务 */
            if (st == SYS_STATE_IDLE &&
                !(Alg_CalibIsOriginValid(1) && Alg_CalibIsOriginValid(2) && Alg_CalibIsOriginValid(3))) {
                hint = "Home all axes first";
            }
            break;
    }

    /* 应用颜色 */
    for (int flow = 0; flow < 2; flow++) {
        for (int i = 0; i < FLOW_MAX_STEPS; i++) {
            StepState_t s = (flow == 0) ? l[i] : t[i];
            if (p->led[flow][i]) UI_SetLed(p->led[flow][i], step_color(s), 255);
            if (p->lbl[flow][i]) {
                lv_obj_set_style_text_color(p->lbl[flow][i], step_color(s), 0);
            }
        }
        /* 标题高亮当前有效流程 */
        if (p->title[flow]) {
            lv_obj_set_style_text_color(p->title[flow],
                (flow == effective_flow(p)) ? COLOR_DARK : COLOR_DIM, 0);
        }
    }

    if (p->hint_next) lv_label_set_text(p->hint_next, hint);
}

/* ==================== 输入处理 ==================== */
/* KEY1=流程选择, KEY2=进入下一步/确认, KEY4=刷新显示 */
static bool page_input(PageBase_t *self, const InputEvent_t *evt)
{
    FlowPriv_t *p = priv_of(self);
    SystemState_t st = DroneDoorFSM_GetCurrentState();

    if (evt->key_id == 1) {
        /* 流程选择（仅空闲/非运动中允许） */
        if (st == SYS_STATE_IDLE) {
            p->flow_sel = !p->flow_sel;
            printf("Flow select: %s\r\n", p->flow_sel ? "TAKEOFF" : "LANDING");
            flow_apply(p);
            return true;
        }
        printf("Cannot switch flow while running\r\n");
        return true;
    }

    if (evt->key_id == 2) {
        /* 进入下一步/确认：复用命令表分发（状态位图权限自动校验） */
        uint8_t flow = effective_flow(p);
        if (st == SYS_STATE_IDLE) {
            ProcessSystemCommand(flow ? "open takeoff" : "open landing");
        } else if (st == SYS_STATE_DOOR_OPEN_WAIT) {
            if (flow == 0) ProcessSystemCommand("home");
            else           ProcessSystemCommand("takeoff_ack");
        } else if (st == SYS_STATE_HOME_ACK_WAIT) {
            ProcessSystemCommand("home_ack");
        } else if (st == SYS_STATE_HOME_FAILED_WAIT) {
            ProcessSystemCommand("home");
        } else {
            printf("No next step in current state\r\n");
        }
        return true;
    }

    if (evt->key_id == 3) {
        /* 取消：停止当前流程并回 IDLE（仅业务流程/运动中状态可取消）
         * 门停在当前位置，位置基准(homed)仍有效，可用 open/close 继续 */
        switch (st) {
            case SYS_STATE_DOOR_OPENING:
            case SYS_STATE_DOOR_OPEN_WAIT:
            case SYS_STATE_HOME_CENTERING:
            case SYS_STATE_HOME_ACK_WAIT:
            case SYS_STATE_HOME_FAILED_WAIT:
            case SYS_STATE_DOOR_CLOSING:
                ProcessSystemCommand("stop");
                printf("Flow cancelled -> IDLE\r\n");
                break;
            default:
                printf("Nothing to cancel in current state\r\n");
                break;
        }
        return true;
    }

    if (evt->key_id == 4) {
        /* 手动刷新显示 */
        App_RequestRefresh();
        return true;
    }

    return false;
}

/* ==================== 页面生命周期 ==================== */
static void page_create(PageBase_t *self)
{
    FlowPriv_t *p = (FlowPriv_t*)calloc(1, sizeof(FlowPriv_t));
    self->priv = p;
    p->flow_sel = 0;

    lv_obj_t *page = lv_obj_create(lv_scr_act());
    UI_APPLY_PAGE_BG(page);
    self->root = page;

    /* 标题栏 */
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, UI_SCREEN_W, UI_HEADER_H);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 12, 0);
    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "Flight Flow");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, UI_FONT_TITLE, 0);

    /* 两个流程面板 */
    const char *flow_titles[2] = { "LANDING", "TAKEOFF" };
    for (int f = 0; f < 2; f++) {
        lv_obj_t *panel = lv_obj_create(page);
        lv_obj_set_size(panel, 220, 236);
        lv_obj_align(panel, f == 0 ? LV_ALIGN_TOP_LEFT : LV_ALIGN_TOP_RIGHT, 10, 42);
        lv_obj_set_style_bg_color(panel, COLOR_WHITE, 0);
        lv_obj_set_style_border_color(panel, lv_color_hex(0xCCCCCC), 0);
        lv_obj_set_style_border_width(panel, 1, 0);
        lv_obj_set_style_radius(panel, 4, 0);
        lv_obj_set_style_pad_all(panel, 8, 0);
        lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);
        
        // 设置面板为垂直flex容器，让行按顺序排列
        lv_obj_set_flex_flow(panel, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(panel, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_column(panel, 4, 0);  // 行间距

        p->title[f] = lv_label_create(panel);
        lv_label_set_text(p->title[f], flow_titles[f]);
        lv_obj_set_style_text_font(p->title[f], UI_FONT_TITLE, 0);
        lv_obj_set_style_text_color(p->title[f], COLOR_DARK, 0);

        for (int i = 0; i < FLOW_MAX_STEPS; i++) {
            const char *name = (f == 0) ? g_landing_names[i] : g_takeoff_names[i];
            lv_obj_t *row = lv_obj_create(panel);
            lv_obj_set_size(row, lv_pct(100), 32);  // 使用百分比宽度，确保适应面板
            lv_obj_set_style_bg_opa(row, LV_OPA_0, 0);
            lv_obj_set_style_border_width(row, 0, 0);
            lv_obj_set_style_pad_all(row, 0, 0);
            lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
            lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_left(row, 4, 0);

            p->led[f][i] = UI_LedCreate(row, COLOR_DIM, 14);
            lv_obj_set_width(p->led[f][i], 20);  // 固定LED宽度
            
            p->lbl[f][i] = lv_label_create(row);
            lv_label_set_text(p->lbl[f][i], name);
            lv_obj_set_style_text_color(p->lbl[f][i], COLOR_DIM, 0);
            lv_obj_set_style_text_font(p->lbl[f][i], UI_FONT_BODY, 0);
            lv_obj_set_style_pad_left(p->lbl[f][i], 6, 0);
            lv_obj_set_width(p->lbl[f][i], lv_pct(90));  // 确保标签占满剩余空间
            
            // 确保LED和标签在同一行且不重叠
            lv_obj_set_align(p->led[f][i], LV_ALIGN_LEFT_MID);
            lv_obj_set_align(p->lbl[f][i], LV_ALIGN_LEFT_MID);
        }
    }

    /* 提示当前可执行动作 */
    p->hint_next = lv_label_create(page);
    lv_label_set_text(p->hint_next, "");
    lv_obj_align(p->hint_next, LV_ALIGN_BOTTOM_MID, 0, -42);
    lv_obj_set_style_text_color(p->hint_next, COLOR_BLUE, 0);
    lv_obj_set_style_text_font(p->hint_next, UI_FONT_TINY, 0);

    /* 底部提示栏（简化标签，保证 480 宽内完整显示） */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Page");
    UI_HintLabelCreate(hint, "KEY1:Flow");
    UI_HintLabelCreate(hint, "KEY2:Next");
    UI_HintLabelCreate(hint, "KEY3:Cancel");
    UI_HintLabelCreate(hint, "KEY4:Refr");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

static void page_show(PageBase_t *self)
{
    lv_obj_clear_flag(self->root, LV_OBJ_FLAG_HIDDEN);
    flow_apply(priv_of(self));
}

static void page_hide(PageBase_t *self)
{
    lv_obj_add_flag(self->root, LV_OBJ_FLAG_HIDDEN);
}

static bool page_refresh(PageBase_t *self)
{
    flow_apply(priv_of(self));
    return false;  /* 流程状态变化由 FSM 状态变化触发整页重绘 */
}

/* ==================== 注册 ==================== */
static PageOps_t s_ops = {
    .create  = page_create,
    .show    = page_show,
    .hide    = page_hide,
    .refresh = page_refresh,
    .input   = page_input,
    .timer   = NULL,
};

static PageBase_t s_page = {
    .name = "flow",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};

void PageFlow_Register(void)
{
    App_RegisterPage(APP_PAGE_FLOW, &s_page);
}
