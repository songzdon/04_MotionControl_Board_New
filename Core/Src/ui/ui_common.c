#include "ui/ui_common.h"
#include "ui/theme.h"
#include "motion_alg.h"
#include <stdio.h>

/* 状态 → 颜色 */
lv_color_t UI_StateColor(SystemState_t state)
{
    switch (state) {
        case SYS_STATE_IDLE:      return COLOR_GREEN;
        case SYS_STATE_HOMING:
        case SYS_STATE_DOOR_OPENING:
        case SYS_STATE_DOOR_OPEN_WAIT:
        case SYS_STATE_HOME_CENTERING:
        case SYS_STATE_HOME_ACK_WAIT:
        case SYS_STATE_HOME_FAILED_WAIT:
        case SYS_STATE_DOOR_CLOSING:
        case SYS_STATE_DEBUG:     return COLOR_YELLOW;
        case SYS_STATE_FAULT:     return COLOR_RED;
        default:                  return COLOR_DIM;
    }
}

lv_color_t UI_SpeedColor(uint32_t pps)
{
    if (pps < 1000) return COLOR_GREEN;
    if (pps < 3000) return COLOR_YELLOW;
    return COLOR_RED;
}

const char* UI_FaultDescription(uint16_t code)
{
    switch (code) {
        case 0x0000: return "No Fault";
        case 0x0010: return "E-Stop Triggered";
        case 0x0011: return "Timeout";
        case 0x0012: return "Sensor Error";
        case 0x0014: return "Watchdog Reset";
        case 0x0015: return "Motor Alarm";
        case 0x0101: return "Door1 Collision";
        case 0x0102: return "Door2 Collision";
        default: return "Unknown Fault";
    }
}

lv_obj_t* UI_LedCreate(lv_obj_t *parent, lv_color_t color, lv_coord_t size)
{
    lv_obj_t *led = lv_led_create(parent);
    lv_led_set_color(led, color);
    lv_led_set_brightness(led, 255);
    lv_obj_set_size(led, size, size);
    return led;
}

void UI_SetLed(lv_obj_t *led, lv_color_t color, uint8_t bright)
{
    if (!led) return;
    lv_led_set_color(led, color);
    lv_led_set_brightness(led, bright);
}

lv_obj_t* UI_LabelCreate(lv_obj_t *parent, const char *text, lv_color_t color)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, color, 0);
    lv_obj_set_style_text_font(lbl, UI_FONT_BODY, 0);
    return lbl;
}

lv_obj_t* UI_HintBarCreate(lv_obj_t *parent)
{
    lv_obj_t *bar = lv_obj_create(parent);
    lv_obj_set_size(bar, UI_SCREEN_W, UI_HINT_H);
    lv_obj_align(bar, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(bar, COLOR_DARK, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    return bar;
}

lv_obj_t* UI_HintLabelCreate(lv_obj_t *parent, const char *text)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(lbl, UI_FONT_TINY, 0);
    return lbl;
}

/* 位置脉冲 → 带符号毫米（四舍五入），与 motion_alg 系数一致 */
int64_t UI_PosToMm(uint8_t hw_axis, int64_t pulse)
{
    uint32_t subdiv = 2000;
    switch (hw_axis) {
        case 1: subdiv = SUBDIV_AXIS1; break;
        case 2: subdiv = SUBDIV_AXIS2; break;
        case 3: subdiv = SUBDIV_AXIS3; break;
        default: break;
    }
    if (subdiv == 0) return 0;
    int64_t half = (int64_t)subdiv / 2;
    if (pulse >= 0) return (pulse * (int64_t)LEAD_MM + half) / subdiv;
    return (pulse * (int64_t)LEAD_MM - half) / subdiv;
}

uint32_t UI_PpsToMms(uint8_t hw_axis, uint32_t pps)
{
    uint32_t subdiv = 2000;
    switch (hw_axis) {
        case 1: subdiv = SUBDIV_AXIS1; break;
        case 2: subdiv = SUBDIV_AXIS2; break;
        case 3: subdiv = SUBDIV_AXIS3; break;
        default: break;
    }
    if (subdiv == 0) return 0;
    return (uint32_t)(((uint64_t)pps * LEAD_MM + subdiv / 2) / subdiv);
}
