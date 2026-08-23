#include "ui/page_fault.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "drone_door_fsm.h"
#include "system_control.h"
#include <stdio.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
typedef struct {
    lv_obj_t *fault_current_code;
    lv_obj_t *fault_current_desc;
} FaultPriv_t;

static FaultPriv_t* priv_of(PageBase_t *self) { return (FaultPriv_t*)self->priv; }

/* ==================== 输入处理 ==================== */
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

/* ==================== 页面创建 ==================== */
static void page_create(PageBase_t *self)
{
    FaultPriv_t *p = (FaultPriv_t*)calloc(1, sizeof(FaultPriv_t));
    self->priv = p;

    lv_obj_t *page = lv_obj_create(lv_scr_act());
    UI_APPLY_PAGE_BG(page);
    self->root = page;

    /* 标题 */
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, UI_SCREEN_W, UI_HEADER_H);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 12, 0);
    UI_LabelCreate(header, "Fault Diagnosis", lv_color_hex(0xFFFFFF));

    /* 故障信息 */
    lv_obj_t *fault_area = lv_obj_create(page);
    lv_obj_set_size(fault_area, 460, 220);
    lv_obj_align(fault_area, LV_ALIGN_TOP_MID, 0, 40);
    lv_obj_set_style_bg_color(fault_area, COLOR_WHITE, 0);
    lv_obj_set_style_border_color(fault_area, lv_color_hex(0xCCCCCC), 0);
    lv_obj_set_style_border_width(fault_area, 1, 0);
    lv_obj_set_style_radius(fault_area, 4, 0);
    lv_obj_set_style_pad_all(fault_area, 10, 0);
    lv_obj_set_flex_flow(fault_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(fault_area, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    UI_LabelCreate(fault_area, "Fault Code: ", COLOR_DARKGRAY);
    p->fault_current_code = lv_label_create(fault_area);
    lv_label_set_text(p->fault_current_code, "0x0000");
    lv_obj_set_style_text_color(p->fault_current_code, COLOR_GREEN, 0);
    lv_obj_set_style_text_font(p->fault_current_code, UI_FONT_BODY, 0);

    UI_LabelCreate(fault_area, "Description: ", COLOR_DARKGRAY);
    p->fault_current_desc = lv_label_create(fault_area);
    lv_label_set_text(p->fault_current_desc, "None");
    lv_obj_set_style_text_color(p->fault_current_desc, COLOR_GREEN, 0);
    lv_obj_set_style_text_font(p->fault_current_desc, UI_FONT_BODY, 0);

    /* 底部提示栏 */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Switch");
    UI_HintLabelCreate(hint, "KEY1:Clear");
    UI_HintLabelCreate(hint, "KEY2:---");
    UI_HintLabelCreate(hint, "KEY3:---");
    UI_HintLabelCreate(hint, "KEY4:---");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

/* ==================== 数据刷新 ==================== */
static void page_refresh(PageBase_t *self)
{
    FaultPriv_t *p = priv_of(self);
    uint16_t fault_code = DroneDoorFSM_GetFaultCode();
    char buf[16];

    if (p->fault_current_code) {
        sprintf(buf, "0x%04X", fault_code);
        lv_label_set_text(p->fault_current_code, buf);
        lv_obj_set_style_text_color(p->fault_current_code, fault_code == 0 ? COLOR_GREEN : COLOR_RED, 0);
    }
    if (p->fault_current_desc) {
        lv_label_set_text(p->fault_current_desc, UI_FaultDescription(fault_code));
        lv_obj_set_style_text_color(p->fault_current_desc, fault_code == 0 ? COLOR_GREEN : COLOR_RED, 0);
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
    .input   = page_input,
    .timer   = NULL,
};
static PageBase_t s_page = {
    .name = "fault",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};
void PageFault_Register(void)
{
    App_RegisterPage(APP_PAGE_FAULT, &s_page);
}
