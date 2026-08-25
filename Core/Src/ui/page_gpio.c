#include "ui/page_gpio.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "sensor_detect.h"
#include "motor_control.h"
#include "led_control.h"
#include <stdio.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
typedef struct {
    uint8_t view;            /* 0=输入, 1=输出 */
    lv_obj_t *in_area;       /* 输入容器 */
    lv_obj_t *out_area;      /* 输出容器 */
    lv_obj_t *view_label;    /* 标题显示 IN/OUT */
    lv_obj_t *in_leds[16];
    lv_obj_t *in_labels[16];
    lv_obj_t *out_leds[10];
    lv_obj_t *out_labels[10];
} GpioPriv_t;

static GpioPriv_t* priv_of(PageBase_t *self) { return (GpioPriv_t*)self->priv; }

/* ==================== 输入组创建（4 行 × 4 个） ==================== */
static void build_input_group(lv_obj_t *parent, GpioPriv_t *p)
{
#if EXT_SENSORS_ENABLED
    const char *names[16] = { "D1C","D1O","D2C","D2O","HML","M1A","M2A","M3A",
                              "HMR","EST","E2","E3","E4","E5","E6","E7" };
    int count = 16;
#else
    const char *names[10] = { "D1C","D1O","D2C","D2O","HML","M1A","M2A","M3A","HMR","EST" };
    int count = 10;
#endif
    int idx = 0;
    for (int row = 0; row < 4 && idx < count; row++) {
        lv_obj_t *flex = lv_obj_create(parent);
        lv_obj_add_flag(flex, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
        lv_obj_set_size(flex, 456, 50);
        lv_obj_set_style_bg_opa(flex, LV_OPA_0, 0);
        lv_obj_set_style_border_width(flex, 0, 0);
        lv_obj_set_style_pad_all(flex, 0, 0);
        lv_obj_set_flex_flow(flex, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(flex, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        for (int c = 0; c < 4 && idx < count; c++, idx++) {
            lv_obj_t *led = UI_LedCreate(flex, lv_color_hex(0x888888), 14);
            lv_led_set_brightness(led, 64);
            p->in_leds[idx] = led;
            p->in_labels[idx] = UI_LabelCreate(flex, names[idx], COLOR_DARKGRAY);
        }
    }
}

/* ==================== 输出组创建（M1-M3 DIR/RUN + L0-L3） ==================== */
static void build_output_group(lv_obj_t *parent, GpioPriv_t *p)
{
    const char *motor_names[3] = { "M1", "M2", "M3" };
    const char *sub_names[2]   = { "DIR", "RUN" };
    for (int m = 0; m < 3; m++) {
        lv_obj_t *flex = lv_obj_create(parent);
        lv_obj_set_size(flex, 456, 50);
        lv_obj_set_style_bg_opa(flex, LV_OPA_0, 0);
        lv_obj_set_style_border_width(flex, 0, 0);
        lv_obj_set_style_pad_all(flex, 0, 0);
        lv_obj_set_flex_flow(flex, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(flex, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        for (int s = 0; s < 2; s++) {
            char lbl[16];
            sprintf(lbl, "%s %s", motor_names[m], sub_names[s]);
            lv_obj_t *led = UI_LedCreate(flex, lv_color_hex(0x888888), 14);
            lv_led_set_brightness(led, 64);
            p->out_leds[m * 2 + s] = led;
            p->out_labels[m * 2 + s] = UI_LabelCreate(flex, lbl, COLOR_DARKGRAY);
        }
    }
    lv_obj_t *led_row = lv_obj_create(parent);
    lv_obj_set_size(led_row, 456, 50);
    lv_obj_set_style_bg_opa(led_row, LV_OPA_0, 0);
    lv_obj_set_style_border_width(led_row, 0, 0);
    lv_obj_set_style_pad_all(led_row, 0, 0);
    lv_obj_set_flex_flow(led_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(led_row, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    for (int i = 0; i < 4; i++) {
        char lbl[8];
        sprintf(lbl, "L%d", i);
        lv_obj_t *led = UI_LedCreate(led_row, lv_color_hex(0x888888), 14);
        lv_led_set_brightness(led, 64);
        p->out_leds[6 + i] = led;
        p->out_labels[6 + i] = UI_LabelCreate(led_row, lbl, COLOR_DARKGRAY);
    }
}

/* ==================== 输入刷新 ==================== */
static void refresh_input(GpioPriv_t *p)
{
    bool in[8] = {
        SensorDetect_IsDoorClamped(1), SensorDetect_IsDoorOpen(1),
        SensorDetect_IsDoorClamped(2), SensorDetect_IsDoorOpen(2),
        SensorDetect_IsHomeFound(),
        SensorDetect_IsMotorAlarm(1), SensorDetect_IsMotorAlarm(2), SensorDetect_IsMotorAlarm(3)
    };
    for (int i = 0; i < 8; i++) {
        if (p->in_leds[i]) UI_SetLed(p->in_leds[i], in[i] ? COLOR_GREEN : lv_color_hex(0x888888), in[i] ? 255 : 64);
    }
#if EXT_SENSORS_ENABLED
    const int ext_led[7] = { 8, 10, 11, 12, 13, 14, 15 };
    for (int i = 0; i < 7; i++) {
        int lidx = ext_led[i];
        if (p->in_leds[lidx]) {
            bool tr = SensorDetect_IsExtTriggered(i + 1);
            UI_SetLed(p->in_leds[lidx], tr ? COLOR_GREEN : lv_color_hex(0x888888), tr ? 255 : 64);
        }
    }
#else
    if (p->in_leds[8]) {
        bool tr = SensorDetect_IsExtTriggered(1);   /* HMR 归中右限位 */
        UI_SetLed(p->in_leds[8], tr ? COLOR_GREEN : lv_color_hex(0x888888), tr ? 255 : 64);
    }
#endif
    if (p->in_leds[9]) {
        bool estop = (HAL_GPIO_ReadPin(EMERGENCY_STOP_GPIO_Port, EMERGENCY_STOP_Pin) == GPIO_PIN_RESET);
        UI_SetLed(p->in_leds[9], estop ? COLOR_RED : lv_color_hex(0x888888), estop ? 255 : 64);
    }
}

/* ==================== 输出刷新 ==================== */
static void refresh_output(GpioPriv_t *p)
{
    for (int m = 0; m < 3; m++) {
        MotorHwHandle_t *hw = MC_GetHwStatus(m + 1);
        if (!hw) continue;
        int base = m * 2;
        if (p->out_leds[base + 0]) {
            bool dir = hw->direction;
            UI_SetLed(p->out_leds[base + 0], dir ? COLOR_BLUE : lv_color_hex(0x888888), dir ? 255 : 64);
        }
        if (p->out_leds[base + 1]) {
            bool run = (hw->state == MOTOR_HW_RUN);
            UI_SetLed(p->out_leds[base + 1], run ? COLOR_YELLOW : lv_color_hex(0x888888), run ? 255 : 64);
        }
    }
    for (int i = 0; i < 4; i++) {
        if (p->out_leds[6 + i]) {
            bool on = LED_GetState(i);
            UI_SetLed(p->out_leds[6 + i], on ? COLOR_GREEN : lv_color_hex(0x888888), on ? 255 : 64);
        }
    }
}

/* 切换视图 */
static void apply_view(GpioPriv_t *p)
{
    if (p->in_area)  lv_obj_add_flag(p->in_area,  LV_OBJ_FLAG_HIDDEN);
    if (p->out_area) lv_obj_add_flag(p->out_area, LV_OBJ_FLAG_HIDDEN);
    if (p->view == 0) {
        if (p->in_area) lv_obj_clear_flag(p->in_area, LV_OBJ_FLAG_HIDDEN);
    } else {
        if (p->out_area) lv_obj_clear_flag(p->out_area, LV_OBJ_FLAG_HIDDEN);
    }
    if (p->view_label) {
        lv_label_set_text(p->view_label, p->view == 0 ? "GPIO Input" : "GPIO Output");
    }
}

/* ==================== 输入处理 ==================== */
static bool page_input(PageBase_t *self, const InputEvent_t *evt)
{
    GpioPriv_t *p = priv_of(self);
    if (evt->key_id == 1) {
        p->view = !p->view;
        apply_view(p);
        printf("[GPIO] view -> %s\r\n", p->view ? "OUT" : "IN");
        return true;
    }
    return false;
}

/* ==================== 页面创建 ==================== */
static void page_create(PageBase_t *self)
{
    GpioPriv_t *p = (GpioPriv_t*)calloc(1, sizeof(GpioPriv_t));
    self->priv = p;
    p->view = 0;

    lv_obj_t *page = lv_obj_create(lv_scr_act());
    UI_APPLY_PAGE_BG(page);
    self->root = page;

    /* 标题（显示 IN/OUT） */
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, UI_SCREEN_W, 24);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 10, 0);
    p->view_label = UI_LabelCreate(header, "GPIO Input", lv_color_hex(0xFFFFFF));

    /* 输入容器（默认显示） */
    p->in_area = lv_obj_create(page);
    lv_obj_set_size(p->in_area, UI_SCREEN_W, 264);
    lv_obj_align(p->in_area, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_bg_color(p->in_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(p->in_area, 0, 0);
    lv_obj_set_style_pad_all(p->in_area, 4, 0);
    lv_obj_set_flex_flow(p->in_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(p->in_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);
    build_input_group(p->in_area, p);

    /* 输出容器（默认隐藏，KEY1 切换） */
    p->out_area = lv_obj_create(page);
    lv_obj_set_size(p->out_area, UI_SCREEN_W, 264);
    lv_obj_align(p->out_area, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_bg_color(p->out_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(p->out_area, 0, 0);
    lv_obj_set_style_pad_all(p->out_area, 4, 0);
    lv_obj_set_flex_flow(p->out_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(p->out_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);
    build_output_group(p->out_area, p);
    lv_obj_add_flag(p->out_area, LV_OBJ_FLAG_HIDDEN);

    /* 底部提示栏（简化标签） */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Page");
    UI_HintLabelCreate(hint, "KEY1:IN/OUT");
    UI_HintLabelCreate(hint, "KEY2:---");
    UI_HintLabelCreate(hint, "KEY3:---");
    UI_HintLabelCreate(hint, "KEY4:---");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

/* ==================== 数据刷新 ==================== */
static bool page_refresh(PageBase_t *self)
{
    GpioPriv_t *p = priv_of(self);
    if (p->view == 0) refresh_input(p);
    else              refresh_output(p);
    return true;   /* GPIO 状态需实时显示 */
}

/* ==================== 生命周期 ==================== */
static void page_show(PageBase_t *self)
{
    lv_obj_clear_flag(self->root, LV_OBJ_FLAG_HIDDEN);
    apply_view(priv_of(self));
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
    .name = "gpio",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};
void PageGpio_Register(void)
{
    App_RegisterPage(APP_PAGE_GPIO, &s_page);
}
