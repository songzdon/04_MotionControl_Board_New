#include "ui.h"
#include "system_control.h"
#include "drone_door_fsm.h"
#include "param_storage.h"
#include <stdio.h>

void ui_switch_page(PageIndex_t page)
{
    if (page >= PAGE_COUNT) return;
    if (page == ui_ctx.current_page) return;

    lv_obj_add_flag(ui_ctx.pages[ui_ctx.current_page], LV_OBJ_FLAG_HIDDEN);
    ui_ctx.current_page = page;
    lv_obj_clear_flag(ui_ctx.pages[page], LV_OBJ_FLAG_HIDDEN);
    printf("Switched to page: %d\n", page);
}

// 按键按下时所在的页面记录（用于释放时正确恢复颜色）
static PageIndex_t key_press_source_page[NUM_KEYS];

void ui_key_event(uint8_t key_id, bool pressed)
{
    if (pressed) {
        // 清除保存提示（下次按键时隐藏）
        if (ui_ctx.param_save_msg && !lv_obj_has_flag(ui_ctx.param_save_msg, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(ui_ctx.param_save_msg, LV_OBJ_FLAG_HIDDEN);
        }

        // 记录按下时的页面
        key_press_source_page[key_id] = ui_ctx.current_page;

        // 当前页面对应标签变灰色
        lv_obj_t *label = ui_ctx.hint_labels[ui_ctx.current_page][key_id];
        if (label) {
            lv_obj_set_style_text_color(label, COLOR_LIGHTGRAY, 0);
        }
    } else {
        // 释放：恢复记录页面对应标签的颜色
        PageIndex_t src_page = key_press_source_page[key_id];

        // 恢复源页面标签
        lv_obj_t *label = ui_ctx.hint_labels[src_page][key_id];
        if (label) {
            lv_obj_set_style_text_color(label, COLOR_WHITE, 0);
        }
        // 如果当前页面与源页面不同（KEY0切页场景），也恢复当前页面
        if (ui_ctx.current_page != src_page) {
            lv_obj_t *cur_label = ui_ctx.hint_labels[ui_ctx.current_page][key_id];
            if (cur_label) {
                lv_obj_set_style_text_color(cur_label, COLOR_WHITE, 0);
            }
        }
        // 释放事件无需执行后续动作
        return;
    }

    printf("KEY%d pressed, page: %d\n", key_id, ui_ctx.current_page);

    if (key_id == 0) {
        PageIndex_t next = (ui_ctx.current_page + 1) % PAGE_COUNT;
        ui_switch_page(next);
        // 切换页面后，新页面的 KEY0 标签也变灰（因为按键仍按住）
        lv_obj_t *new_label = ui_ctx.hint_labels[ui_ctx.current_page][0];
        if (new_label) {
            lv_obj_set_style_text_color(new_label, COLOR_LIGHTGRAY, 0);
        }
        return;
    }

    switch (ui_ctx.current_page) {
        case PAGE_MAIN:
            switch (key_id) {
                case 1: ProcessSystemCommand("open landing"); break;   // 默认降落流程开舱
                case 2: ProcessSystemCommand("close"); break;
                case 3: ProcessSystemCommand("calib_home 1"); break;   // 固定回零 M1
                case 4: ProcessSystemCommand("stop"); break;
                default: break;
            }
            break;

        case PAGE_PARAM:
            switch (key_id) {
                case 1: ui_param_select_next(); break;
                case 2: ui_param_save(); break;
                case 3: ui_param_decrease(); break;
                case 4: ui_param_increase(); break;
                default: break;
            }
            break;

        case PAGE_FAULT:
            switch (key_id) {
                case 1: DroneDoorFSM_ClearFault(); break;
                default: break;
            }
            break;

        case PAGE_GPIO_IN:
        case PAGE_GPIO_OUT:
            // GPIO监控页面无需按键操作，仅用于查看
            break;

        default: break;
    }

    ui_update_data();
}

// ==================== 参数操作（新逻辑） ====================
void ui_param_select_next(void)
{
    ui_ctx.param_selected = (ui_ctx.param_selected + 1) % UI_PARAM_COUNT;

    for (int i = 0; i < UI_PARAM_COUNT; i++) {        if (ui_ctx.param_labels[i]) {
            if (i == ui_ctx.param_selected) {
                // 深蓝背景 + 白色边框
                lv_obj_set_style_bg_color(ui_ctx.param_labels[i], lv_color_hex(0x1976D2), 0);
                lv_obj_set_style_border_width(ui_ctx.param_labels[i], 2, 0);
                // 同时设置数值标签文字为白色
                if (ui_ctx.param_values[i]) {
                    lv_obj_set_style_text_color(ui_ctx.param_values[i], lv_color_hex(0xFFFFFF), 0);
                }
            } else {
                // 普通：白色背景
                lv_obj_set_style_bg_color(ui_ctx.param_labels[i], COLOR_WHITE, 0);
                lv_obj_set_style_border_width(ui_ctx.param_labels[i], 0, 0);
                // 数值标签恢复蓝色
                if (ui_ctx.param_values[i]) {
                    lv_obj_set_style_text_color(ui_ctx.param_values[i], COLOR_BLUE, 0);
                }
            }
        }
    }
    // 滚动参数区，使选中项可见
    if (ui_ctx.param_labels[ui_ctx.param_selected]) {
        lv_obj_scroll_to_view(ui_ctx.param_labels[ui_ctx.param_selected], LV_ANIM_OFF);
    }
    printf("Param selected: %d\n", ui_ctx.param_selected);
}

void ui_param_save(void)
{
    printf("Params saved: Dist=%d, Open=%d, Close=%d, Accel=%d, OpenPos=%d, Push=%d, Home=%d, CenterDir=%d\n",
           ui_ctx.params.center_distance,
           ui_ctx.params.door_speed,
           ui_ctx.params.door_close_speed,
           ui_ctx.params.acceleration,
           ui_ctx.params.door_open_pos,
           ui_ctx.params.center_push_speed,
           ui_ctx.params.home_search_speed,
           ui_ctx.params.center_direction);

    // 1. 写入 FSM 状态机（立即生效）
    DroneDoorFSM_SetMotionParams(
        ui_ctx.params.center_distance,
        ui_ctx.params.door_speed,
        ui_ctx.params.door_close_speed,
        ui_ctx.params.acceleration,
        ui_ctx.params.door_open_pos,
        ui_ctx.params.center_push_speed,
        ui_ctx.params.home_search_speed
    );
    DroneDoorFSM_SetCenterDirection((uint8_t)ui_ctx.params.center_direction);

    // 2. 写入 EEPROM（断电不丢失）
    StorageResult_t eeprom_ok = STORAGE_OK;
    uint16_t val;

    val = (uint16_t)ui_ctx.params.center_distance;
    if (ParamStorage_Write(PARAM_ID_CENTER_DISTANCE, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.door_speed;
    if (ParamStorage_Write(PARAM_ID_DOOR_SPEED, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.door_close_speed;
    if (ParamStorage_Write(PARAM_ID_DOOR_CLOSE_SPEED, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.acceleration;
    if (ParamStorage_Write(PARAM_ID_ACCELERATION, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.door_open_pos;
    if (ParamStorage_Write(PARAM_ID_DOOR_OPEN_POS, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.center_push_speed;
    if (ParamStorage_Write(PARAM_ID_CENTER_PUSH_SPEED, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.home_search_speed;
    if (ParamStorage_Write(PARAM_ID_HOME_SEARCH_SPEED, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    val = ui_ctx.params.center_direction;
    if (ParamStorage_Write(PARAM_ID_CENTER_DIR, &val, sizeof(val)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;

    // 各轴最大速度（uint32_t 系统参数，立即应用到算法层限速）
    uint32_t mval;
    mval = ui_ctx.params.motor1_max_speed;
    if (ParamStorage_Write(PARAM_ID_MOTOR1_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;
    mval = ui_ctx.params.motor2_max_speed;
    if (ParamStorage_Write(PARAM_ID_MOTOR2_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;
    mval = ui_ctx.params.motor3_max_speed;
    if (ParamStorage_Write(PARAM_ID_MOTOR3_MAX_SPEED, &mval, sizeof(mval)) != STORAGE_OK)
        eeprom_ok = STORAGE_ERROR;
    DroneDoorFSM_SetAxisMaxSpeeds(ui_ctx.params.motor1_max_speed,
                                  ui_ctx.params.motor2_max_speed,
                                  ui_ctx.params.motor3_max_speed);

    // 3. 显示保存提示
    if (ui_ctx.param_save_msg) {
        if (eeprom_ok == STORAGE_OK) {
            lv_label_set_text(ui_ctx.param_save_msg, "Saved!");
            lv_obj_set_style_text_color(ui_ctx.param_save_msg, COLOR_GREEN, 0);
        } else {
            lv_label_set_text(ui_ctx.param_save_msg, "Save failed");
            lv_obj_set_style_text_color(ui_ctx.param_save_msg, COLOR_RED, 0);
        }
        lv_obj_clear_flag(ui_ctx.param_save_msg, LV_OBJ_FLAG_HIDDEN);
        // 2 秒后隐藏（建议在 update 中处理）
    }
}

void ui_param_decrease(void)
{
    uint16_t *params[] = {
        &ui_ctx.params.center_distance,
        &ui_ctx.params.door_speed,
        &ui_ctx.params.door_close_speed,
        &ui_ctx.params.acceleration,
        &ui_ctx.params.door_open_pos,
        &ui_ctx.params.center_push_speed,
        &ui_ctx.params.home_search_speed,
        &ui_ctx.params.motor1_max_speed,
        &ui_ctx.params.motor2_max_speed,
        &ui_ctx.params.motor3_max_speed,
        &ui_ctx.params.center_direction
    };
    int step[] = {10, 100, 100, 100, 10, 100, 100, 100, 100, 100, 1};
    int min_val[] = {10, 100, 100, 100, 10, 500, 500, 200, 200, 200, 0};

    int idx = ui_ctx.param_selected;
    if (*(params[idx]) > min_val[idx]) {
        *(params[idx]) -= step[idx];
        ui_update_data();
        printf("Param[%d] decreased to: %d\n", idx, *(params[idx]));
    }
}

void ui_param_increase(void)
{
    uint16_t *params[] = {
        &ui_ctx.params.center_distance,
        &ui_ctx.params.door_speed,
        &ui_ctx.params.door_close_speed,
        &ui_ctx.params.acceleration,
        &ui_ctx.params.door_open_pos,
        &ui_ctx.params.center_push_speed,
        &ui_ctx.params.home_search_speed,
        &ui_ctx.params.motor1_max_speed,
        &ui_ctx.params.motor2_max_speed,
        &ui_ctx.params.motor3_max_speed,
        &ui_ctx.params.center_direction
    };
    int step[] = {10, 100, 100, 100, 10, 100, 100, 100, 100, 100, 1};
    int max_val[] = {1000, 5000, 5000, 5000, 1000, 5000, 5000, 5000, 5000, 5000, 1};

    int idx = ui_ctx.param_selected;
    if (*(params[idx]) < max_val[idx]) {
        *(params[idx]) += step[idx];
        ui_update_data();
        printf("Param[%d] increased to: %d\n", idx, *(params[idx]));
    }
}

SystemParams_t* ui_get_params(void)
{
    return &ui_ctx.params;
}