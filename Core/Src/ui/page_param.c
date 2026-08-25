#include "ui/page_param.h"
#include "ui/theme.h"
#include "ui/ui_common.h"
#include "ui/app.h"
#include "drone_door_fsm.h"
#include "param_storage.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ==================== 页面私有数据 ==================== */
typedef struct {
    lv_obj_t *param_labels[UI_PARAM_COUNT];
    lv_obj_t *param_values[UI_PARAM_COUNT];
    lv_obj_t *param_save_msg;
    uint8_t   param_selected;
    uint32_t  save_msg_tick;
} ParamPriv_t;

static ParamPriv_t* priv_of(PageBase_t *self) { return (ParamPriv_t*)self->priv; }

/* ==================== 参数操作 ==================== */
static void param_apply_highlight(ParamPriv_t *p)
{
    for (int i = 0; i < UI_PARAM_COUNT; i++) {
        if (!p->param_labels[i]) continue;
        if (i == p->param_selected) {
            lv_obj_set_style_bg_color(p->param_labels[i], lv_color_hex(0x1976D2), 0);
            lv_obj_set_style_border_width(p->param_labels[i], 2, 0);
            if (p->param_values[i]) lv_obj_set_style_text_color(p->param_values[i], lv_color_hex(0xFFFFFF), 0);
        } else {
            lv_obj_set_style_bg_color(p->param_labels[i], COLOR_WHITE, 0);
            lv_obj_set_style_border_width(p->param_labels[i], 0, 0);
            if (p->param_values[i]) lv_obj_set_style_text_color(p->param_values[i], COLOR_BLUE, 0);
        }
    }
    if (p->param_labels[p->param_selected]) {
        lv_obj_scroll_to_view(p->param_labels[p->param_selected], LV_ANIM_OFF);
    }
}

static void param_save(ParamPriv_t *p)
{
    SystemParams_t *sp = App_GetParams();

    DroneDoorFSM_SetMotionParams(sp->center_distance, sp->door_speed, sp->door_close_speed,
                                 sp->acceleration, sp->door_open_pos, sp->center_push_speed,
                                 sp->home_search_speed);
    DroneDoorFSM_SetCenterDirection((uint8_t)sp->center_direction);
    DroneDoorFSM_SetAxisMaxSpeeds(sp->motor1_max_speed, sp->motor2_max_speed, sp->motor3_max_speed);

    /* 写入 EEPROM */
    StorageResult_t ok = STORAGE_OK;
    uint16_t val;
    val = sp->center_distance;      if (ParamStorage_Write(PARAM_ID_CENTER_DISTANCE,  &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->door_speed;           if (ParamStorage_Write(PARAM_ID_DOOR_SPEED,       &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->door_close_speed;     if (ParamStorage_Write(PARAM_ID_DOOR_CLOSE_SPEED, &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->acceleration;         if (ParamStorage_Write(PARAM_ID_ACCELERATION,     &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->door_open_pos;        if (ParamStorage_Write(PARAM_ID_DOOR_OPEN_POS,    &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->center_push_speed;    if (ParamStorage_Write(PARAM_ID_CENTER_PUSH_SPEED,&val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->home_search_speed;    if (ParamStorage_Write(PARAM_ID_HOME_SEARCH_SPEED,&val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;
    val = sp->center_direction;     if (ParamStorage_Write(PARAM_ID_CENTER_DIR,       &val, sizeof(val)) != STORAGE_OK) ok = STORAGE_ERROR;

    uint32_t mval;
    mval = sp->motor1_max_speed;    if (ParamStorage_Write(PARAM_ID_MOTOR1_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK) ok = STORAGE_ERROR;
    mval = sp->motor2_max_speed;    if (ParamStorage_Write(PARAM_ID_MOTOR2_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK) ok = STORAGE_ERROR;
    mval = sp->motor3_max_speed;    if (ParamStorage_Write(PARAM_ID_MOTOR3_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK) ok = STORAGE_ERROR;

    if (p->param_save_msg) {
        lv_label_set_text(p->param_save_msg, (ok == STORAGE_OK) ? "Saved!" : "Save failed");
        lv_obj_set_style_text_color(p->param_save_msg, (ok == STORAGE_OK) ? COLOR_GREEN : COLOR_RED, 0);
        lv_obj_clear_flag(p->param_save_msg, LV_OBJ_FLAG_HIDDEN);
        p->save_msg_tick = HAL_GetTick();
    }
}

static void param_adjust(ParamPriv_t *p, int delta)
{
    SystemParams_t *sp = App_GetParams();
    uint16_t *params[UI_PARAM_COUNT] = {
        &sp->center_distance, &sp->door_speed, &sp->door_close_speed, &sp->acceleration,
        &sp->door_open_pos, &sp->center_push_speed, &sp->home_search_speed,
        &sp->motor1_max_speed, &sp->motor2_max_speed, &sp->motor3_max_speed,
        &sp->center_direction
    };
    const int step[UI_PARAM_COUNT] = {10, 100, 100, 100, 10, 100, 100, 500, 500, 500, 1};
    const int maxv[UI_PARAM_COUNT] = {1000, 50000, 50000, 5000, 1000, 50000, 50000, 50000, 50000, 50000, 1};
    const int minv[UI_PARAM_COUNT] = {10, 200, 200, 100, 10, 200, 200, 200, 200, 200, 0};

    int idx = p->param_selected;
    int v = (int)*params[idx] + delta * step[idx];
    if (v < minv[idx]) v = minv[idx];
    if (v > maxv[idx]) v = maxv[idx];
    *params[idx] = (uint16_t)v;
    printf("Param[%d] -> %d\n", idx, *params[idx]);
}

/* ==================== 输入处理 ==================== */
static bool page_input(PageBase_t *self, const InputEvent_t *evt)
{
    ParamPriv_t *p = priv_of(self);
    if (evt->key_id == 1) {
        p->param_selected = (p->param_selected + 1) % UI_PARAM_COUNT;
        param_apply_highlight(p);
    } else if (evt->key_id == 2) {
        param_save(p);
    } else if (evt->key_id == 3) {
        param_adjust(p, -1);
    } else if (evt->key_id == 4) {
        param_adjust(p, +1);
    } else {
        return false;
    }
    return true;
}

/* ==================== 页面创建 ==================== */
static void page_create(PageBase_t *self)
{
    ParamPriv_t *p = (ParamPriv_t*)calloc(1, sizeof(ParamPriv_t));
    self->priv = p;
    p->param_selected = 0;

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
    UI_LabelCreate(header, "Parameters", lv_color_hex(0xFFFFFF));

    /* 参数列表（可滚动） */
    lv_obj_t *param_area = lv_obj_create(page);
    lv_obj_set_size(param_area, 460, 230);
    lv_obj_align(param_area, LV_ALIGN_TOP_MID, 0, 40);
    lv_obj_set_style_bg_color(param_area, COLOR_WHITE, 0);
    lv_obj_set_style_border_color(param_area, lv_color_hex(0xCCCCCC), 0);
    lv_obj_set_style_border_width(param_area, 1, 0);
    lv_obj_set_style_radius(param_area, 4, 0);
    lv_obj_set_style_pad_all(param_area, 4, 0);
    lv_obj_set_flex_flow(param_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(param_area, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scroll_dir(param_area, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(param_area, LV_SCROLLBAR_MODE_OFF);

    const char *names[UI_PARAM_COUNT] = {
        "Home Dist (mm):", "Open Speed (PPS):", "Close Speed (PPS):", "Accel (PPS/s):",
        "Door Open (mm):", "Push Speed (PPS):", "Home Speed (PPS):",
        "M1 Max (PPS):", "M2 Max (PPS):", "M3 Max (PPS):", "Center Dir:"
    };
    const char *ranges[UI_PARAM_COUNT] = {
        "[10~1000]", "[200~50000]", "[200~50000]", "[100~5000]",
        "[10~1000]", "[200~50000]", "[200~50000]",
        "[200~50000]", "[200~50000]", "[200~50000]", "[0~1]"
    };
    const int defaults[UI_PARAM_COUNT] = {50, 3000, 3000, 1000, 10, 3000, 3000, 50000, 50000, 50000, 0};

    for (int i = 0; i < UI_PARAM_COUNT; i++) {
        lv_obj_t *row = lv_obj_create(param_area);
        lv_obj_set_size(row, 450, 26);
        lv_obj_set_style_bg_color(row, (i == 0) ? COLOR_LIGHTBLUE : COLOR_WHITE, 0);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_pad_all(row, 4, 0);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        p->param_labels[i] = row;
        UI_LabelCreate(row, names[i], COLOR_DARKGRAY);

        p->param_values[i] = lv_label_create(row);
        char buf[24];
        sprintf(buf, "%d  %s", defaults[i], ranges[i]);
        lv_label_set_text(p->param_values[i], buf);
        lv_obj_set_style_text_font(p->param_values[i], UI_FONT_BODY, 0);
        lv_obj_set_style_text_color(p->param_values[i], COLOR_BLUE, 0);
    }

    /* 保存提示 */
    p->param_save_msg = UI_LabelCreate(page, "", COLOR_GREEN);
    lv_obj_align(p->param_save_msg, LV_ALIGN_BOTTOM_MID, 0, -40);
    lv_obj_add_flag(p->param_save_msg, LV_OBJ_FLAG_HIDDEN);

    /* 底部提示栏 */
    lv_obj_t *hint = UI_HintBarCreate(page);
    UI_HintLabelCreate(hint, "KEY0:Switch");
    UI_HintLabelCreate(hint, "KEY1:Select");
    UI_HintLabelCreate(hint, "KEY2:Save");
    UI_HintLabelCreate(hint, "KEY3:Dec");
    UI_HintLabelCreate(hint, "KEY4:Inc");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

/* ==================== 数据刷新 ==================== */
static bool page_refresh(PageBase_t *self)
{
    ParamPriv_t *p = priv_of(self);
    SystemParams_t *sp = App_GetParams();
    const char *ranges[UI_PARAM_COUNT] = {
        "[10~1000]", "[200~50000]", "[200~50000]", "[100~5000]",
        "[10~1000]", "[200~50000]", "[200~50000]",
        "[200~50000]", "[200~50000]", "[200~50000]", "[0~1]"
    };
    uint16_t vals[UI_PARAM_COUNT] = {
        sp->center_distance, sp->door_speed, sp->door_close_speed, sp->acceleration,
        sp->door_open_pos, sp->center_push_speed, sp->home_search_speed,
        sp->motor1_max_speed, sp->motor2_max_speed, sp->motor3_max_speed, sp->center_direction
    };
    char buf[24];
    bool changed = false;
    for (int i = 0; i < UI_PARAM_COUNT; i++) {
        if (p->param_values[i]) {
            sprintf(buf, "%d  %s", vals[i], ranges[i]);
            lv_label_set_text(p->param_values[i], buf);
            changed = true;
        }
    }

    /* 保存提示 2 秒后自动隐藏 */
    if (p->save_msg_tick && (HAL_GetTick() - p->save_msg_tick > 2000)) {
        p->save_msg_tick = 0;
        lv_obj_add_flag(p->param_save_msg, LV_OBJ_FLAG_HIDDEN);
        changed = true;
    }

    return changed;
}

/* ==================== 生命周期 ==================== */
static void page_show(PageBase_t *self)
{
    lv_obj_clear_flag(self->root, LV_OBJ_FLAG_HIDDEN);
    param_apply_highlight(priv_of(self));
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
    .name = "param",
    .root = NULL,
    .active = false,
    .ops = &s_ops,
    .priv = NULL,
};
void PageParam_Register(void)
{
    App_RegisterPage(APP_PAGE_PARAM, &s_page);
}
