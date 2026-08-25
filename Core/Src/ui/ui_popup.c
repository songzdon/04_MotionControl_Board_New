#include "ui/ui_popup.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "log_system.h"
#include <stdio.h>
#include <string.h>

/* ==================== 弹窗私有数据 ==================== */
typedef struct {
    lv_obj_t *popup;
    lv_obj_t *title_label;
    lv_obj_t *message_label;
    lv_obj_t *confirm_btn;
    bool visible;
    PopupType_t current_type;
} PopupContext_t;

static PopupContext_t s_popup = {0};

/* 弹窗配置 */
static const PopupConfig_t s_popup_configs[POPUP_TYPE_COUNT] = {
    [POPUP_TYPE_MANUAL_HOMING] = {
        .title = "Warning",
        .message = "Manual homing required",
        .allow_manual_dismiss = true
    }
};

/* ==================== 弹窗控制实现 ==================== */

void UI_Popup_Init(void)
{
    LOG_INI("UI Popup System Initialized");
}

static void create_popup_ui(void)
{
    if (s_popup.popup != NULL) return; // 已创建

    lv_obj_t *popup = lv_obj_create(lv_scr_act());
    lv_obj_set_size(popup, 280, 140);
    lv_obj_center(popup);
    lv_obj_set_style_bg_color(popup, lv_color_hex(0xF0F0F0), 0);
    lv_obj_set_style_border_color(popup, lv_color_hex(0x000000), 0);
    lv_obj_set_style_border_width(popup, 2, 0);
    lv_obj_set_style_radius(popup, 8, 0);
    lv_obj_set_style_pad_all(popup, 16, 0);
    lv_obj_set_flex_flow(popup, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(popup, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(popup, 12, 0);
    
    // 标题
    lv_obj_t *title = lv_label_create(popup);
    lv_obj_set_style_text_font(title, UI_FONT_TITLE, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xFF0000), 0);
    lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
    
    // 消息
    lv_obj_t *message = lv_label_create(popup);
    lv_obj_set_style_text_font(message, UI_FONT_BODY, 0);
    lv_obj_set_style_text_color(message, lv_color_hex(0x000000), 0);
    lv_obj_set_style_text_align(message, LV_TEXT_ALIGN_CENTER, 0);
    
    // 确认按钮
    lv_obj_t *btn = lv_btn_create(popup);
    lv_obj_set_size(btn, 120, 36);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x0000FF), 0);
    lv_obj_set_style_radius(btn, 4, 0);
    
    lv_obj_t *btn_label = lv_label_create(btn);
    lv_label_set_text(btn_label, "KEY0 Confirm");
    lv_obj_set_style_text_color(btn_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(btn_label, UI_FONT_BODY, 0);
    lv_obj_center(btn_label);
    
    s_popup.popup = popup;
    s_popup.title_label = title;
    s_popup.message_label = message;
    s_popup.confirm_btn = btn;
    lv_obj_add_flag(popup, LV_OBJ_FLAG_HIDDEN);
}

void UI_Popup_Show(PopupType_t type)
{
    if (type >= POPUP_TYPE_COUNT) return;
    
    if (s_popup.popup == NULL) {
        create_popup_ui();
    }
    
    const PopupConfig_t *config = &s_popup_configs[type];
    
    lv_label_set_text(s_popup.title_label, config->title);
    lv_label_set_text(s_popup.message_label, config->message);
    
    lv_obj_clear_flag(s_popup.popup, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_popup.popup);
    
    s_popup.visible = true;
    s_popup.current_type = type;
    
    LOG_FSM("Popup shown: type=%d, message='%s'", type, config->message);
}

void UI_Popup_Hide(void)
{
    if (s_popup.popup != NULL && s_popup.visible) {
        lv_obj_add_flag(s_popup.popup, LV_OBJ_FLAG_HIDDEN);
        s_popup.visible = false;
        LOG_FSM("Popup hidden");
    }
}

bool UI_Popup_IsVisible(void)
{
    return s_popup.visible;
}

bool UI_Popup_HandleInput(uint8_t key_id)
{
    if (!s_popup.visible) return false;
    
    if (key_id == 0) { // KEY0确认关闭
        UI_Popup_Hide();
        return true; // 已处理
    }
    
    return false; // 未处理，传递给其他处理
}

void UI_Popup_Task(void)
{
    // 弹窗系统主任务，如果有定时更新逻辑可在这里实现
    // 当前实现静态弹窗，无需定期更新
}