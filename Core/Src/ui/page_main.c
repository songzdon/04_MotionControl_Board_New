#include "ui/page_main.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "drone_door_fsm.h"
#include "sensor_detect.h"
#include "motion_alg.h"
#include "system_control.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
typedef struct {
    lv_obj_t *state_led;
    lv_obj_t *state_label;
    lv_obj_t *estop_led;
    lv_obj_t *estop_label;
    lv_obj_t *fault_led;
    lv_obj_t *fault_label;
    lv_obj_t *uptime_label;
    lv_obj_t *pos_label[3];
    lv_obj_t *speed_label[3];
    lv_obj_t *home_led[3];     /* 三轴回零状态 LED */
    lv_obj_t *home_label[3];   /* 三轴回零状态文字 */
    lv_obj_t *door_led[2];
    lv_obj_t *door_label[2];
} MainPriv_t;

static MainPriv_t* priv_of(PageBase_t *self) { return (MainPriv_t*)self->priv; }

/* ==================== 输入处理（仅清除错误，无业务操作） ==================== */
static bool page_input(PageBase_t *self, const InputEvent_t *evt)
{
    (void)self;
    if (evt->key_id == 1) {
        DroneDoorFSM_ClearFault();
        printf("Fault cleared\r\n");
        return true;
    }
    return false;
}

/* ==================== 页面创建（保留现有浅色样式） ==================== */
static void page_create(PageBase_t *self)
{
    MainPriv_t *p = (MainPriv_t*)calloc(1, sizeof(MainPriv_t));
    self->priv = p;

    lv_obj_t *page = lv_obj_create(lv_scr_act());
    UI_APPLY_PAGE_BG(page);
    self->root = page;

    /* ---- 顶部标题栏 ---- */
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, UI_SCREEN_W, UI_HEADER_H);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 12, 0);
    lv_obj_set_style_pad_right(header, 12, 0);

    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "Drone Nest v1.0");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, UI_FONT_BODY, 0);

    /* 状态 LED + 标签 */
    lv_obj_t *status_container = lv_obj_create(header);
    lv_obj_set_size(status_container, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(status_container, LV_OPA_0, 0);
    lv_obj_set_style_border_width(status_container, 0, 0);
    lv_obj_set_style_pad_all(status_container, 0, 0);
    lv_obj_set_flex_flow(status_container, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(status_container, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    p->state_led = UI_LedCreate(status_container, COLOR_GREEN, 14);
    p->state_label = UI_LabelCreate(status_container, "IDLE", lv_color_hex(0xFFFFFF));

    /* 运行时长 */
    p->uptime_label = UI_LabelCreate(header, "UP 00:00:00", lv_color_hex(0xCCCCCC));

    /* ---- 状态行（急停 + 故障） ---- */
    lv_obj_t *status_row = lv_obj_create(page);
    lv_obj_set_size(status_row, UI_SCREEN_W, 28);
    lv_obj_align(status_row, LV_ALIGN_TOP_MID, 0, UI_HEADER_H);
    lv_obj_set_style_bg_color(status_row, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(status_row, 0, 0);
    lv_obj_set_style_pad_all(status_row, 4, 0);
    lv_obj_set_flex_flow(status_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(status_row, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    p->estop_led = UI_LedCreate(status_row, lv_color_hex(0x888888), 14);
    p->estop_label = UI_LabelCreate(status_row, "E-Stop: OFF", COLOR_DARKGRAY);

    p->fault_led = UI_LedCreate(status_row, COLOR_GREEN, 14);
    p->fault_label = UI_LabelCreate(status_row, "Fault: None", COLOR_DARKGRAY);

    /* ---- 数据区域 ---- */
    lv_obj_t *data_area = lv_obj_create(page);
    lv_obj_set_size(data_area, UI_SCREEN_W, 148);
    lv_obj_align(data_area, LV_ALIGN_TOP_MID, 0, UI_HEADER_H + 28);
    lv_obj_set_style_bg_color(data_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(data_area, 0, 0);
    lv_obj_set_style_pad_all(data_area, 4, 0);
    lv_obj_set_flex_flow(data_area, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(data_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    /* 左列：位置 */
    lv_obj_t *col_left = lv_obj_create(data_area);
    lv_obj_set_size(col_left, 220, 140);
    lv_obj_set_style_bg_color(col_left, COLOR_WHITE, 0);
    lv_obj_set_style_border_color(col_left, lv_color_hex(0xDDDDDD), 0);
    lv_obj_set_style_border_width(col_left, 1, 0);
    lv_obj_set_style_radius(col_left, 4, 0);
    lv_obj_set_style_pad_all(col_left, 6, 0);
    lv_obj_set_flex_flow(col_left, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(col_left, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *lbl_pos_title = UI_LabelCreate(col_left, "POSITION", lv_color_hex(0x888888));
    (void)lbl_pos_title;
    for (int i = 0; i < 3; i++) {
        char t[32];
        sprintf(t, "M%d:0mm,0pulse", i + 1);
        p->pos_label[i] = UI_LabelCreate(col_left, t, COLOR_DARKGRAY);
    }

    /* 右列：速度 */
    lv_obj_t *col_right = lv_obj_create(data_area);
    lv_obj_set_size(col_right, 220, 140);
    lv_obj_set_style_bg_color(col_right, COLOR_WHITE, 0);
    lv_obj_set_style_border_color(col_right, lv_color_hex(0xDDDDDD), 0);
    lv_obj_set_style_border_width(col_right, 1, 0);
    lv_obj_set_style_radius(col_right, 4, 0);
    lv_obj_set_style_pad_all(col_right, 6, 0);
    lv_obj_set_flex_flow(col_right, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(col_right, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *lbl_speed_title = UI_LabelCreate(col_right, "SPEED", lv_color_hex(0x888888));
    (void)lbl_speed_title;
    for (int i = 0; i < 3; i++) {
        char t[32];
        sprintf(t, "M%d:0mm/s,0pps", i + 1);
        p->speed_label[i] = UI_LabelCreate(col_right, t, COLOR_DARKGRAY);
    }

    /* ---- 回零状态行（M1/M2/M3 每轴独立状态） ---- */
    lv_obj_t *home_row = lv_obj_create(page);
    lv_obj_add_flag(home_row, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_set_size(home_row, UI_SCREEN_W, 28);
    lv_obj_align(home_row, LV_ALIGN_TOP_MID, 0, 212);
    lv_obj_set_style_bg_color(home_row, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(home_row, 0, 0);
    lv_obj_set_style_pad_all(home_row, 4, 0);
    lv_obj_set_flex_flow(home_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(home_row, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    /* 行标题 */
    lv_obj_t *home_title = UI_LabelCreate(home_row, "HOME:", COLOR_DARKGRAY);
    (void)home_title;
    for (int i = 0; i < 3; i++) {
        lv_obj_t *c = lv_obj_create(home_row);
        lv_obj_add_flag(c, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
        lv_obj_set_size(c, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_style_bg_opa(c, LV_OPA_0, 0);
        lv_obj_set_style_border_width(c, 0, 0);
        lv_obj_set_style_pad_all(c, 0, 0);
        lv_obj_set_flex_flow(c, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(c, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        char ht[16];
        sprintf(ht, "M%d:", i + 1);
        p->home_led[i] = UI_LedCreate(c, COLOR_DIM, 14);
        p->home_label[i] = UI_LabelCreate(c, ht, COLOR_DARKGRAY);
    }

    /* ---- 门状态行 ---- */
    lv_obj_t *door_row = lv_obj_create(page);
    lv_obj_add_flag(door_row, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_set_size(door_row, UI_SCREEN_W, 28);
    lv_obj_align(door_row, LV_ALIGN_TOP_MID, 0, 242);
    lv_obj_set_style_bg_color(door_row, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(door_row, 0, 0);
    lv_obj_set_style_pad_all(door_row, 4, 0);
    lv_obj_set_flex_flow(door_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(door_row, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    for (int i = 0; i < 2; i++) {
        lv_obj_t *c = lv_obj_create(door_row);
        lv_obj_add_flag(c, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
        lv_obj_set_size(c, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_style_bg_opa(c, LV_OPA_0, 0);
        lv_obj_set_style_border_width(c, 0, 0);
        lv_obj_set_style_pad_all(c, 0, 0);
        lv_obj_set_flex_flow(c, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(c, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        char t[32];
        sprintf(t, "Door%d: Closed", i + 1);
        p->door_led[i] = UI_LedCreate(c, COLOR_GREEN, 14);
        p->door_label[i] = UI_LabelCreate(c, t, COLOR_DARKGRAY);
    }

    /* ---- 底部提示栏（仅清除错误） ---- */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Page");
    UI_HintLabelCreate(hint, "KEY1:Clear");
    UI_HintLabelCreate(hint, "KEY2:---");
    UI_HintLabelCreate(hint, "KEY3:---");
    UI_HintLabelCreate(hint, "KEY4:---");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

/* ==================== 数据刷新（变化检测） ==================== */
static bool page_refresh(PageBase_t *self)
{
    MainPriv_t *p = priv_of(self);
    char buf[80];
    bool changed = false;

    SystemState_t state = DroneDoorFSM_GetCurrentState();
    bool estop = DroneDoorFSM_CheckEmergencyStop();
    uint16_t fault_code = DroneDoorFSM_GetFaultCode();

    /* 系统运行时长（变化检测） */
    static uint32_t boot_tick = 0;
    if (boot_tick == 0) boot_tick = HAL_GetTick();
    uint32_t elapsed = (HAL_GetTick() - boot_tick) / 1000;
    static uint32_t last_uptime_sec = 0xFFFFFFFF;
    if (elapsed != last_uptime_sec) {
        last_uptime_sec = elapsed;
        changed = true;
        sprintf(buf, "UP %02lu:%02lu:%02lu", (unsigned long)(elapsed/3600),
                (unsigned long)((elapsed%3600)/60), (unsigned long)(elapsed%60));
        lv_label_set_text(p->uptime_label, buf);
    }

    /* 状态（变化检测） */
    static SystemState_t last_state = (SystemState_t)0xFF;
    if (state != last_state) {
        last_state = state;
        changed = true;
        lv_label_set_text(p->state_label, DroneDoorFSM_GetStateDescription(state));
        lv_obj_set_style_text_color(p->state_label, UI_StateColor(state), 0);
        UI_SetLed(p->state_led, UI_StateColor(state), 255);
    }

    /* 急停（变化检测） */
    static bool last_estop = false;
    if (estop != last_estop) {
        last_estop = estop;
        changed = true;
        lv_label_set_text(p->estop_label, estop ? "E-Stop: ON" : "E-Stop: OFF");
        lv_obj_set_style_text_color(p->estop_label, estop ? COLOR_RED : COLOR_DARKGRAY, 0);
        UI_SetLed(p->estop_led, estop ? COLOR_RED : lv_color_hex(0x888888), 255);
    }

    /* 故障（变化检测：故障码变化 或 状态进入FAULT时更新，保证UI一致） */
    static uint16_t last_fault = 0xFFFF;
    static SystemState_t last_fault_state = (SystemState_t)0xFF;
    if (fault_code != last_fault || state != last_fault_state) {
        last_fault = fault_code;
        last_fault_state = state;
        changed = true;
        /* FAULT 态但无故障码 → 处于"等待回零"状态（如急停释放后未标定），单独提示 */
        if (fault_code == 0 && state == SYS_STATE_FAULT) {
            lv_label_set_text(p->fault_label, "Fault: Need Homing");
            lv_obj_set_style_text_color(p->fault_label, COLOR_RED, 0);
            UI_SetLed(p->fault_led, COLOR_RED, 255);
        } else if (fault_code == 0) {
            lv_label_set_text(p->fault_label, "Fault: None");
            lv_obj_set_style_text_color(p->fault_label, COLOR_GREEN, 0);
            UI_SetLed(p->fault_led, COLOR_GREEN, 255);
        } else {
            sprintf(buf, "Fault: 0x%04X", fault_code);
            lv_label_set_text(p->fault_label, buf);
            lv_obj_set_style_text_color(p->fault_label, COLOR_RED, 0);
            UI_SetLed(p->fault_led, COLOR_RED, 255);
        }
    }

    /* 位置（变化检测） */
    static int64_t last_pos[3] = { INT64_MIN, INT64_MIN, INT64_MIN };
    for (int i = 0; i < 3; i++) {
        int64_t pos = Alg_GetCurrentPulse(i);
        if (pos != last_pos[i]) {
            last_pos[i] = pos;
            changed = true;
            int64_t mm = UI_PosToMm(i + 1, pos);
            sprintf(buf, "M%d:%ldmm,%ldpulse", i + 1, (long)mm, (long)pos);
            lv_label_set_text(p->pos_label[i], buf);
        }
    }

    /* 速度（变化检测） */
    static uint32_t last_speed[3] = { UINT32_MAX, UINT32_MAX, UINT32_MAX };
    for (int i = 0; i < 3; i++) {
        uint32_t spd = Alg_GetCurrentSpeed(i);
        if (spd != last_speed[i]) {
            last_speed[i] = spd;
            changed = true;
            uint32_t mms = UI_PpsToMms(i + 1, spd);
            sprintf(buf, "M%d:%lumm/s,%lupps", i + 1, (unsigned long)mms, (unsigned long)spd);
            lv_label_set_text(p->speed_label[i], buf);
            lv_obj_set_style_text_color(p->speed_label[i], UI_SpeedColor(spd), 0);
        }
    }

    /* 回零状态（变化检测）：每轴独立显示 UNKNOWN/HOMING/HOMED/FAILED */
    static int8_t last_home[3] = { -1, -1, -1 };
    for (int i = 0; i < 3; i++) {
        AxisHomeState_t hs = Alg_GetAxisHomeState(i + 1);
        if ((int8_t)hs != last_home[i]) {
            last_home[i] = (int8_t)hs;
            changed = true;
            const char *hs_name;
            lv_color_t c;
            switch (hs) {
                case AXIS_HOME_HOMED:  hs_name = "OK";  c = COLOR_GREEN; break;
                case AXIS_HOME_HOMING: hs_name = "..";  c = COLOR_YELLOW; break;
                case AXIS_HOME_FAILED: hs_name = "FAIL"; c = COLOR_RED; break;
                default:               hs_name = "--";  c = COLOR_DIM; break;
            }
            sprintf(buf, "M%d:%s", i + 1, hs_name);
            lv_label_set_text(p->home_label[i], buf);
            UI_SetLed(p->home_led[i], c, 255);
        }
    }

    /* 门状态（变化检测） */
    static bool last_clamped[2] = { false, false };
    static bool last_open[2] = { false, false };
    for (int i = 0; i < 2; i++) {
        bool clamped = SensorDetect_IsDoorClamped(i + 1);
        bool open = SensorDetect_IsDoorOpen(i + 1);
        if (clamped != last_clamped[i] || open != last_open[i]) {
            last_clamped[i] = clamped;
            last_open[i] = open;
            changed = true;
            const char *desc = clamped ? "CLAMPED!" : (open ? "Open" : "Closed");
            lv_color_t c = clamped ? COLOR_RED : (open ? COLOR_YELLOW : COLOR_GREEN);
            sprintf(buf, "Door%d: %s", i + 1, desc);
            lv_label_set_text(p->door_label[i], buf);
            lv_obj_set_style_text_color(p->door_label[i], c, 0);
            UI_SetLed(p->door_led[i], c, 255);
        }
    }

    return changed;
}

/* ==================== 生命周期 ==================== */
static void page_show(PageBase_t *self)
{
    lv_obj_clear_flag(self->root, LV_OBJ_FLAG_HIDDEN);
    page_refresh(self);
}
static void page_hide(PageBase_t *self)
{
    lv_obj_add_flag(self->root, LV_OBJ_FLAG_HIDDEN);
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
    .name = "main",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};
void PageMain_Register(void)
{
    App_RegisterPage(APP_PAGE_HOME, &s_page);
}
