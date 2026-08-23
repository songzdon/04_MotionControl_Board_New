#include "ui/page_gpio_in.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "sensor_detect.h"
#include <stdio.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
typedef struct {
    lv_obj_t *leds[16];
    lv_obj_t *labels[16];
} GpioInPriv_t;

static GpioInPriv_t* priv_of(PageBase_t *self) { return (GpioInPriv_t*)self->priv; }

/* ==================== 页面创建 ==================== */
static void page_create(PageBase_t *self)
{
    GpioInPriv_t *p = (GpioInPriv_t*)calloc(1, sizeof(GpioInPriv_t));
    self->priv = p;

    lv_obj_t *page = lv_obj_create(lv_scr_act());
    UI_APPLY_PAGE_BG(page);
    self->root = page;

    /* 标题 */
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, UI_SCREEN_W, 24);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 10, 0);
    UI_LabelCreate(header, "GPIO Input", lv_color_hex(0xFFFFFF));

    /* 数据区域：每行 4 个，共 4 行 */
    lv_obj_t *data_area = lv_obj_create(page);
    lv_obj_set_size(data_area, UI_SCREEN_W, 264);
    lv_obj_align(data_area, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_bg_color(data_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(data_area, 0, 0);
    lv_obj_set_style_pad_all(data_area, 4, 0);
    lv_obj_set_flex_flow(data_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(data_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);

#if EXT_SENSORS_ENABLED
    const char *names[16] = { "D1C","D1O","D2C","D2O","HML","M1A","M2A","M3A","HMR","EST","E2","E3","E4","E5","E6","E7" };
    int count = 16;
#else
    const char *names[10] = { "D1C","D1O","D2C","D2O","HML","M1A","M2A","M3A","HMR","EST" };
    int count = 10;
#endif

    int idx = 0;
    for (int row = 0; row < 4 && idx < count; row++) {
        lv_obj_t *flex = lv_obj_create(data_area);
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
            p->leds[idx] = led;
            p->labels[idx] = UI_LabelCreate(flex, names[idx], COLOR_DARKGRAY);
        }
    }

    /* 底部提示栏 */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Switch");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

/* ==================== 数据刷新 ==================== */
static void page_refresh(PageBase_t *self)
{
    GpioInPriv_t *p = priv_of(self);

    /* 8 个基础输入：D1C/D1O/D2C/D2O/HML/M1A/M2A/M3A */
    bool in[8] = {
        SensorDetect_IsDoorClamped(1), SensorDetect_IsDoorOpen(1),
        SensorDetect_IsDoorClamped(2), SensorDetect_IsDoorOpen(2),
        SensorDetect_IsHomeFound(),
        SensorDetect_IsMotorAlarm(1), SensorDetect_IsMotorAlarm(2), SensorDetect_IsMotorAlarm(3)
    };
    for (int i = 0; i < 8; i++) {
        if (p->leds[i]) {
            UI_SetLed(p->leds[i], in[i] ? COLOR_GREEN : lv_color_hex(0x888888), in[i] ? 255 : 64);
        }
    }

    /* 扩展/右限位：HMR(led8) 始终，E2~E7 按宏 */
#if EXT_SENSORS_ENABLED
    const int ext_led[7] = { 8, 10, 11, 12, 13, 14, 15 };
    for (int i = 0; i < 7; i++) {
        int lidx = ext_led[i];
        if (p->leds[lidx]) {
            bool tr = SensorDetect_IsExtTriggered(i + 1);
            UI_SetLed(p->leds[lidx], tr ? COLOR_GREEN : lv_color_hex(0x888888), tr ? 255 : 64);
        }
    }
#else
    if (p->leds[8]) {
        bool tr = SensorDetect_IsExtTriggered(1);   /* HMR = 归中右限位 */
        UI_SetLed(p->leds[8], tr ? COLOR_GREEN : lv_color_hex(0x888888), tr ? 255 : 64);
    }
#endif

    /* 急停输入（led9） */
    if (p->leds[9]) {
        bool estop_in = (HAL_GPIO_ReadPin(EMERGENCY_STOP_GPIO_Port, EMERGENCY_STOP_Pin) == GPIO_PIN_RESET);
        UI_SetLed(p->leds[9], estop_in ? COLOR_RED : lv_color_hex(0x888888), estop_in ? 255 : 64);
    }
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
    .input   = NULL,
    .timer   = NULL,
};
static PageBase_t s_page = {
    .name = "gpio_in",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};
void PageGpioIn_Register(void)
{
    App_RegisterPage(APP_PAGE_GPIO_IN, &s_page);
}
