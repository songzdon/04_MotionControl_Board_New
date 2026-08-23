#include "ui/page_gpio_out.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "motor_control.h"
#include "led_control.h"
#include <stdio.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
typedef struct {
    lv_obj_t *leds[10];
    lv_obj_t *labels[10];
} GpioOutPriv_t;

static GpioOutPriv_t* priv_of(PageBase_t *self) { return (GpioOutPriv_t*)self->priv; }

/* ==================== 页面创建 ==================== */
static void page_create(PageBase_t *self)
{
    GpioOutPriv_t *p = (GpioOutPriv_t*)calloc(1, sizeof(GpioOutPriv_t));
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
    UI_LabelCreate(header, "GPIO Output", lv_color_hex(0xFFFFFF));

    lv_obj_t *data_area = lv_obj_create(page);
    lv_obj_set_size(data_area, UI_SCREEN_W, 264);
    lv_obj_align(data_area, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_bg_color(data_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(data_area, 0, 0);
    lv_obj_set_style_pad_all(data_area, 4, 0);
    lv_obj_set_flex_flow(data_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(data_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);

    /* M1/M2/M3：DIR/RUN */
    const char *motor_names[3] = { "M1", "M2", "M3" };
    const char *sub_names[2]   = { "DIR", "RUN" };
    for (int m = 0; m < 3; m++) {
        lv_obj_t *flex = lv_obj_create(data_area);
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
            p->leds[m * 2 + s] = led;
            p->labels[m * 2 + s] = UI_LabelCreate(flex, lbl, COLOR_DARKGRAY);
        }
    }

    /* L0~L3 */
    lv_obj_t *led_row = lv_obj_create(data_area);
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
        p->leds[6 + i] = led;
        p->labels[6 + i] = UI_LabelCreate(led_row, lbl, COLOR_DARKGRAY);
    }

    /* 底部提示栏 */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Switch");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

/* ==================== 数据刷新 ==================== */
static void page_refresh(PageBase_t *self)
{
    GpioOutPriv_t *p = priv_of(self);

    for (int m = 0; m < 3; m++) {
        MotorHwHandle_t *hw = MC_GetHwStatus(m + 1);
        if (!hw) continue;
        int base = m * 2;
        if (p->leds[base + 0]) {
            bool dir = hw->direction;
            UI_SetLed(p->leds[base + 0], dir ? COLOR_BLUE : lv_color_hex(0x888888), dir ? 255 : 64);
        }
        if (p->leds[base + 1]) {
            bool run = (hw->state == MOTOR_HW_RUN);
            UI_SetLed(p->leds[base + 1], run ? COLOR_YELLOW : lv_color_hex(0x888888), run ? 255 : 64);
        }
    }

    for (int i = 0; i < 4; i++) {
        if (p->leds[6 + i]) {
            bool on = LED_GetState(i);
            UI_SetLed(p->leds[6 + i], on ? COLOR_GREEN : lv_color_hex(0x888888), on ? 255 : 64);
        }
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
    .name = "gpio_out",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};
void PageGpioOut_Register(void)
{
    App_RegisterPage(APP_PAGE_GPIO_OUT, &s_page);
}
