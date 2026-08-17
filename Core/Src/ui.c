#include "ui.h"
#include <stdio.h>
#include <string.h>

UI_Context_t ui_ctx = {0};

// ==================== 辅助函数 ====================
static lv_obj_t* create_hint_bar(lv_obj_t *parent);
static lv_obj_t* create_hint_label(lv_obj_t *parent, const char *text);
static lv_obj_t* create_led(lv_obj_t *parent, lv_color_t color);

// ==================== 辅助函数实现 ====================
static lv_obj_t* create_led(lv_obj_t *parent, lv_color_t color)
{
    lv_obj_t *led = lv_led_create(parent);
    lv_led_set_color(led, color);
    lv_led_set_brightness(led, 255);
    lv_obj_set_size(led, 14, 14);
    // lv_obj_set_style_shadow_width(led, 0, 0);   // 关闭阴影，避免被父容器裁剪
    return led;
}

static lv_obj_t* create_hint_bar(lv_obj_t *parent)
{
    lv_obj_t *bar = lv_obj_create(parent);
    lv_obj_set_size(bar, 480, 36);
    lv_obj_align(bar, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_color(bar, COLOR_DARKGRAY, 0);
    lv_obj_set_style_border_color(bar, lv_color_hex(0x555555), 0);
    lv_obj_set_style_border_width(bar, 1, 0);
    lv_obj_set_style_pad_all(bar, 4, 0);
    lv_obj_set_style_pad_left(bar, 6, 0);
    lv_obj_set_style_pad_right(bar, 6, 0);
    lv_obj_set_flex_flow(bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    return bar;
}

static lv_obj_t* create_hint_label(lv_obj_t *parent, const char *text)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_pad_left(label, 2, 0);
    lv_obj_set_style_pad_right(label, 2, 0);
    return label;
}

// ==================== 页面1：主监控 ====================
static void create_page_main(void)
{
    lv_obj_t *page = lv_obj_create(lv_scr_act());
    lv_obj_set_size(page, 480, 320);
    lv_obj_set_style_bg_color(page, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_pad_all(page, 0, 0);
    ui_ctx.pages[PAGE_MAIN] = page;

    // ---- 顶部标题栏 ----
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, 480, 36);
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
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);

    // 状态 LED + 标签
    lv_obj_t *status_container = lv_obj_create(header);
    lv_obj_set_size(status_container, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(status_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(status_container, LV_OPA_0, 0);
    lv_obj_set_style_border_width(status_container, 0, 0);
    lv_obj_set_style_pad_all(status_container, 0, 0);
    lv_obj_set_flex_flow(status_container, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(status_container, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    
    ui_ctx.main_state_led = create_led(status_container, COLOR_GREEN);
    ui_ctx.main_state_label = lv_label_create(status_container);
    lv_label_set_text(ui_ctx.main_state_label, "IDLE");
    lv_obj_set_style_text_color(ui_ctx.main_state_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(ui_ctx.main_state_label, &lv_font_montserrat_14, 0);

    // 运行时长标签
    ui_ctx.main_uptime_label = lv_label_create(header);
    lv_label_set_text(ui_ctx.main_uptime_label, "UP 00:00:00");
    lv_obj_set_style_text_color(ui_ctx.main_uptime_label, lv_color_hex(0xCCCCCC), 0);
    lv_obj_set_style_text_font(ui_ctx.main_uptime_label, &lv_font_montserrat_12, 0);

    // ---- 状态行 (急停 + 故障) ----
    lv_obj_t *status_row = lv_obj_create(page);
    lv_obj_set_size(status_row, 480, 28);
    lv_obj_align(status_row, LV_ALIGN_TOP_MID, 0, 36);
    lv_obj_set_style_bg_color(status_row, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(status_row, 0, 0);
    lv_obj_set_style_pad_all(status_row, 4, 0);
    lv_obj_set_flex_flow(status_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(status_row, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    ui_ctx.main_estop_led = create_led(status_row, lv_color_hex(0x888888));
    ui_ctx.main_estop_label = lv_label_create(status_row);
    lv_label_set_text(ui_ctx.main_estop_label, "E-Stop: OFF");
    lv_obj_set_style_text_font(ui_ctx.main_estop_label, &lv_font_montserrat_14, 0);

    ui_ctx.main_fault_led = create_led(status_row, COLOR_GREEN);
    ui_ctx.main_fault_label = lv_label_create(status_row);
    lv_label_set_text(ui_ctx.main_fault_label, "Fault: None");
    lv_obj_set_style_text_font(ui_ctx.main_fault_label, &lv_font_montserrat_14, 0);

    // ---- 数据区域 ----
    lv_obj_t *data_area = lv_obj_create(page);
    lv_obj_set_size(data_area, 480, 178);
    lv_obj_align(data_area, LV_ALIGN_TOP_MID, 0, 64);
    lv_obj_set_style_bg_color(data_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(data_area, 0, 0);
    lv_obj_set_style_pad_all(data_area, 4, 0);
    lv_obj_set_flex_flow(data_area, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(data_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    // 左列：位置 + 进度条
    lv_obj_t *col_left = lv_obj_create(data_area);
    lv_obj_set_size(col_left, 220, 170);
    lv_obj_set_style_bg_color(col_left, COLOR_WHITE, 0);
    lv_obj_set_style_border_color(col_left, lv_color_hex(0xDDDDDD), 0);
    lv_obj_set_style_border_width(col_left, 1, 0);
    lv_obj_set_style_radius(col_left, 4, 0);
    lv_obj_set_style_pad_all(col_left, 6, 0);
    lv_obj_set_flex_flow(col_left, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(col_left, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *lbl_pos_title = lv_label_create(col_left);
    lv_label_set_text(lbl_pos_title, "POSITION");
    lv_obj_set_style_text_font(lbl_pos_title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_pos_title, lv_color_hex(0x888888), 0);

    // M1 位置 + 进度条
    ui_ctx.main_pos1_label = lv_label_create(col_left);
    lv_label_set_text(ui_ctx.main_pos1_label, "M1: 0");
    lv_obj_set_style_text_font(ui_ctx.main_pos1_label, &lv_font_montserrat_14, 0);

    ui_ctx.main_bar1 = lv_bar_create(col_left);
    lv_obj_set_size(ui_ctx.main_bar1, 200, 8);
    lv_bar_set_range(ui_ctx.main_bar1, 0, 50000);
    lv_bar_set_value(ui_ctx.main_bar1, 0, LV_ANIM_ON);

    // M2 位置 + 进度条
    ui_ctx.main_pos2_label = lv_label_create(col_left);
    lv_label_set_text(ui_ctx.main_pos2_label, "M2: 0");
    lv_obj_set_style_text_font(ui_ctx.main_pos2_label, &lv_font_montserrat_14, 0);

    ui_ctx.main_bar2 = lv_bar_create(col_left);
    lv_obj_set_size(ui_ctx.main_bar2, 200, 8);
    lv_bar_set_range(ui_ctx.main_bar2, 0, 50000);
    lv_bar_set_value(ui_ctx.main_bar2, 0, LV_ANIM_ON);

    // M3 位置 + 进度条
    ui_ctx.main_pos3_label = lv_label_create(col_left);
    lv_label_set_text(ui_ctx.main_pos3_label, "M3: 0");
    lv_obj_set_style_text_font(ui_ctx.main_pos3_label, &lv_font_montserrat_14, 0);

    ui_ctx.main_bar3 = lv_bar_create(col_left);
    lv_obj_set_size(ui_ctx.main_bar3, 200, 8);
    lv_bar_set_range(ui_ctx.main_bar3, 0, 50000);
    lv_bar_set_value(ui_ctx.main_bar3, 0, LV_ANIM_ON);

    // 右列：速度
    lv_obj_t *col_right = lv_obj_create(data_area);
    lv_obj_set_size(col_right, 220, 170);
    lv_obj_set_style_bg_color(col_right, COLOR_WHITE, 0);
    lv_obj_set_style_border_color(col_right, lv_color_hex(0xDDDDDD), 0);
    lv_obj_set_style_border_width(col_right, 1, 0);
    lv_obj_set_style_radius(col_right, 4, 0);
    lv_obj_set_style_pad_all(col_right, 6, 0);
    lv_obj_set_flex_flow(col_right, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(col_right, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *lbl_speed_title = lv_label_create(col_right);
    lv_label_set_text(lbl_speed_title, "SPEED (PPS)");
    lv_obj_set_style_text_font(lbl_speed_title, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(lbl_speed_title, lv_color_hex(0x888888), 0);

    ui_ctx.main_speed1_label = lv_label_create(col_right);
    lv_label_set_text(ui_ctx.main_speed1_label, "M1: 0");
    lv_obj_set_style_text_font(ui_ctx.main_speed1_label, &lv_font_montserrat_14, 0);

    ui_ctx.main_speed2_label = lv_label_create(col_right);
    lv_label_set_text(ui_ctx.main_speed2_label, "M2: 0");
    lv_obj_set_style_text_font(ui_ctx.main_speed2_label, &lv_font_montserrat_14, 0);

    ui_ctx.main_speed3_label = lv_label_create(col_right);
    lv_label_set_text(ui_ctx.main_speed3_label, "M3: 0");
    lv_obj_set_style_text_font(ui_ctx.main_speed3_label, &lv_font_montserrat_14, 0);

    // ---- 门状态行 ----
    lv_obj_t *door_row = lv_obj_create(page);
    lv_obj_add_flag(door_row, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_set_size(door_row, 480, 28);
    lv_obj_align(door_row, LV_ALIGN_TOP_MID, 0, 242);
    lv_obj_set_style_bg_color(door_row, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(door_row, 0, 0);
    lv_obj_set_style_pad_all(door_row, 4, 0);
    lv_obj_set_flex_flow(door_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(door_row, LV_FLEX_ALIGN_SPACE_AROUND, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    // 门1
    lv_obj_t *door1_container = lv_obj_create(door_row);
    lv_obj_add_flag(door1_container, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_set_size(door1_container, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(door1_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(door1_container, LV_OPA_0, 0);
    lv_obj_set_style_border_width(door1_container, 0, 0);
    lv_obj_set_style_pad_all(door1_container, 0, 0);
    lv_obj_set_flex_flow(door1_container, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(door1_container, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    ui_ctx.main_door1_led = create_led(door1_container, COLOR_GREEN);
    ui_ctx.main_door1_label = lv_label_create(door1_container);
    lv_label_set_text(ui_ctx.main_door1_label, "Door1: Closed");
    lv_obj_set_style_text_font(ui_ctx.main_door1_label, &lv_font_montserrat_14, 0);

    // 门2
    lv_obj_t *door2_container = lv_obj_create(door_row);
    lv_obj_add_flag(door2_container, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_set_size(door2_container, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_color(door2_container, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(door2_container, LV_OPA_0, 0);
    lv_obj_set_style_border_width(door2_container, 0, 0);
    lv_obj_set_style_pad_all(door2_container, 0, 0);
    lv_obj_set_flex_flow(door2_container, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(door2_container, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    ui_ctx.main_door2_led = create_led(door2_container, COLOR_GREEN);
    ui_ctx.main_door2_label = lv_label_create(door2_container);
    lv_label_set_text(ui_ctx.main_door2_label, "Door2: Closed");
    lv_obj_set_style_text_font(ui_ctx.main_door2_label, &lv_font_montserrat_14, 0);

    // ---- 底部提示栏 ----
    lv_obj_t *hint = create_hint_bar(page);
    ui_ctx.hint_labels[PAGE_MAIN][0] = create_hint_label(hint, "KEY0:Switch");
    ui_ctx.hint_labels[PAGE_MAIN][1] = create_hint_label(hint, "KEY1:Open");
    ui_ctx.hint_labels[PAGE_MAIN][2] = create_hint_label(hint, "KEY2:Close");
    ui_ctx.hint_labels[PAGE_MAIN][3] = create_hint_label(hint, "KEY3:Home");
    ui_ctx.hint_labels[PAGE_MAIN][4] = create_hint_label(hint, "KEY4:Stop");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

// ==================== 页面2：参数调整（重写按键逻辑） ====================
static void create_page_param(void)
{
    lv_obj_t *page = lv_obj_create(lv_scr_act());
    lv_obj_set_size(page, 480, 320);
    lv_obj_set_style_bg_color(page, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_pad_all(page, 0, 0);
    ui_ctx.pages[PAGE_PARAM] = page;

    // ---- 标题 ----
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, 480, 36);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 12, 0);

    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "Parameters");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);

    // ---- 参数列表（可滚动） ----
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

    const char *names[] = {"Home Dist (mm):", "Open Speed (PPS):", "Close Speed (PPS):",
                           "Accel (PPS/s):", "Door Open (mm):", "Push Speed (PPS):", "Home Speed (PPS):",
                           "M1 Max (PPS):", "M2 Max (PPS):", "M3 Max (PPS):", "Center Dir:"};
    const char *ranges[] = {"[10~1000]", "[100~5000]", "[100~5000]", "[100~5000]",
                            "[10~1000]", "[500~5000]", "[500~5000]",
                            "[200~5000]", "[200~5000]", "[200~5000]", "[0~1]"};
    int16_t defaults[] = {50, 1000, 1000, 500, 10, 3000, 3000, 5000, 5000, 5000, 0};

    for (int i = 0; i < UI_PARAM_COUNT; i++) {
        lv_obj_t *row = lv_obj_create(param_area);
        lv_obj_set_size(row, 450, 26);
        lv_obj_set_style_bg_color(row, (i == 0) ? COLOR_LIGHTBLUE : COLOR_WHITE, 0);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_pad_all(row, 4, 0);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        ui_ctx.param_labels[i] = row;
        lv_obj_t *name_label = lv_label_create(row);
        lv_label_set_text(name_label, names[i]);
        lv_obj_set_style_text_font(name_label, &lv_font_montserrat_14, 0);

        ui_ctx.param_values[i] = lv_label_create(row);
        char buf[24];
        sprintf(buf, "%d  %s", defaults[i], ranges[i]);
        lv_label_set_text(ui_ctx.param_values[i], buf);
        lv_obj_set_style_text_font(ui_ctx.param_values[i], &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(ui_ctx.param_values[i], COLOR_BLUE, 0);
    }

    // 保存提示标签
    ui_ctx.param_save_msg = lv_label_create(page);
    lv_label_set_text(ui_ctx.param_save_msg, "");
    lv_obj_align(ui_ctx.param_save_msg, LV_ALIGN_BOTTOM_MID, 0, -40);
    lv_obj_set_style_text_font(ui_ctx.param_save_msg, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(ui_ctx.param_save_msg, COLOR_GREEN, 0);
    lv_obj_add_flag(ui_ctx.param_save_msg, LV_OBJ_FLAG_HIDDEN);

    // 初始化
    ui_ctx.params.center_distance = 50;
    ui_ctx.params.door_speed = 1000;
    ui_ctx.params.door_close_speed = 1000;
    ui_ctx.params.acceleration = 500;
    ui_ctx.params.door_open_pos = 10;
    ui_ctx.params.center_push_speed = 3000;
    ui_ctx.params.home_search_speed = 3000;
    ui_ctx.params.center_direction = 0;   // 默认反向推出
    ui_ctx.params.motor1_max_speed = 5000;
    ui_ctx.params.motor2_max_speed = 5000;
    ui_ctx.params.motor3_max_speed = 5000;
    ui_ctx.param_selected = 0;

    // ---- 底部提示栏 ----
    lv_obj_t *hint = create_hint_bar(page);
    ui_ctx.hint_labels[PAGE_PARAM][0] = create_hint_label(hint, "KEY0:Switch");
    ui_ctx.hint_labels[PAGE_PARAM][1] = create_hint_label(hint, "KEY1:Select");
    ui_ctx.hint_labels[PAGE_PARAM][2] = create_hint_label(hint, "KEY2:Save");
    ui_ctx.hint_labels[PAGE_PARAM][3] = create_hint_label(hint, "KEY3:Dec");
    ui_ctx.hint_labels[PAGE_PARAM][4] = create_hint_label(hint, "KEY4:Inc");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

static void create_page_fault(void)
{
    lv_obj_t *page = lv_obj_create(lv_scr_act());
    lv_obj_set_size(page, 480, 320);
    lv_obj_set_style_bg_color(page, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_pad_all(page, 0, 0);
    ui_ctx.pages[PAGE_FAULT] = page;

    // 标题
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, 480, 36);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_all(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 12, 0);

    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "Fault Diagnosis");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);

    // 故障信息（简化）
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

    lv_obj_t *clbl = lv_label_create(fault_area);
    lv_label_set_text(clbl, "Fault Code: ");
    ui_ctx.fault_current_code = lv_label_create(fault_area);
    lv_label_set_text(ui_ctx.fault_current_code, "0x0000");
    lv_obj_set_style_text_color(ui_ctx.fault_current_code, COLOR_GREEN, 0);
    lv_obj_set_style_text_font(ui_ctx.fault_current_code, &lv_font_montserrat_14, 0);

    lv_obj_t *dlbl = lv_label_create(fault_area);
    lv_label_set_text(dlbl, "Description: ");
    ui_ctx.fault_current_desc = lv_label_create(fault_area);
    lv_label_set_text(ui_ctx.fault_current_desc, "None");
    lv_obj_set_style_text_color(ui_ctx.fault_current_desc, COLOR_GREEN, 0);
    lv_obj_set_style_text_font(ui_ctx.fault_current_desc, &lv_font_montserrat_14, 0);

    // 底部提示栏
    lv_obj_t *hint = create_hint_bar(page);
    ui_ctx.hint_labels[PAGE_FAULT][0] = create_hint_label(hint, "KEY0:Switch");
    ui_ctx.hint_labels[PAGE_FAULT][1] = create_hint_label(hint, "KEY1:Clear");
    ui_ctx.hint_labels[PAGE_FAULT][2] = create_hint_label(hint, "KEY2:---");
    ui_ctx.hint_labels[PAGE_FAULT][3] = create_hint_label(hint, "KEY3:---");
    ui_ctx.hint_labels[PAGE_FAULT][4] = create_hint_label(hint, "KEY4:---");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

#define CREATE_LED_LABEL(parent, text, idx, is_in) \
    do { \
        lv_obj_t *cont = lv_obj_create(parent); \
        lv_obj_add_flag(cont, LV_OBJ_FLAG_OVERFLOW_VISIBLE); \
        lv_obj_set_size(cont, LV_SIZE_CONTENT, 20); \
        lv_obj_set_style_bg_opa(cont, LV_OPA_0, 0); \
        lv_obj_set_style_border_width(cont, 0, 0); \
        lv_obj_set_style_pad_all(cont, 0, 0); \
        lv_obj_set_flex_flow(cont, LV_FLEX_FLOW_ROW); \
        lv_obj_set_flex_align(cont, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER); \
        \
        lv_obj_t *led = lv_led_create(cont); \
        lv_led_set_color(led, lv_color_hex(0x888888)); \
        lv_led_set_brightness(led, 128); \
        lv_obj_set_size(led, 14, 14); \
        \
        lv_obj_t *label = lv_label_create(cont); \
        lv_label_set_text(label, text); \
        lv_obj_set_style_text_color(label, lv_color_hex(0x000000), 0); \
        lv_obj_set_style_text_font(label, &lv_font_montserrat_12, 0); \
        lv_obj_set_style_pad_left(label, 4, 0); \
        \
        if (is_in) { \
            ui_ctx.gpio_in_leds[idx] = led; \
            ui_ctx.gpio_in_labels[idx] = label; \
        } else { \
            ui_ctx.gpio_out_leds[idx] = led; \
            ui_ctx.gpio_out_labels[idx] = label; \
        } \
    } while(0)

// ==================== 页面5：GPIO输入监控 ====================
static void create_page_gpio_in(void)
{
    lv_obj_t *page = lv_obj_create(lv_scr_act());
    lv_obj_set_size(page, 480, 320);
    lv_obj_set_style_bg_color(page, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_pad_all(page, 0, 0);
    ui_ctx.pages[PAGE_GPIO_IN] = page;

    // ---- 标题（24px） ----
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, 480, 24);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 10, 0);
    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "GPIO Input");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_14, 0);

    // ---- 数据区域（不分区，16个输入连续网格，每行4个×4行） ----
    lv_obj_t *data_area = lv_obj_create(page);
    lv_obj_set_size(data_area, 480, 264);   // 高度自适应
    lv_obj_align(data_area, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_bg_color(data_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(data_area, 0, 0);
    lv_obj_set_style_pad_all(data_area, 4, 0);
    lv_obj_set_style_pad_bottom(data_area, 10, 0);      // 底部留一点空间
    lv_obj_set_flex_flow(data_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(data_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);

    // 输入名称：D1C, D1O, D2C, D2O, HML(归中左限位), M1A, M2A, M3A, HMR(归中右限位), E2~E8
    const char *in_names[16] = {
        "D1C", "D1O", "D2C", "D2O",
        "HML", "M1A", "M2A", "M3A",
        "HMR", "E2", "E3", "E4",
        "E5", "E6", "E7", "E8"
    };

    // 每行4个，共4行（不分组）
    for (int row = 0; row < 4; row++) {
        lv_obj_t *flex = lv_obj_create(data_area);
        lv_obj_add_flag(flex, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
        lv_obj_set_size(flex, 456, 50);
        lv_obj_set_style_bg_opa(flex, LV_OPA_0, 0);
        lv_obj_set_style_border_width(data_area, 2, 0);
        lv_obj_set_style_border_color(data_area, lv_color_hex(0xCCCCCC), 0);
        lv_obj_set_style_pad_all(flex, 0, 0);
        lv_obj_set_style_pad_bottom(flex, 2, 0);
        lv_obj_set_flex_flow(flex, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(flex, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        for (int c = 0; c < 4; c++) {
            int idx = row * 4 + c;
            CREATE_LED_LABEL(flex, in_names[idx], idx, 1);
        }
    }

    // ---- 底部提示栏（32px） ----
    lv_obj_t *hint = create_hint_bar(page);
    lv_obj_set_size(hint, 480, 32);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_clean(hint);
    lv_obj_set_flex_flow(hint, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(hint, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    ui_ctx.hint_labels[PAGE_GPIO_IN][0] = create_hint_label(hint, "KEY0:Switch");
    ui_ctx.hint_labels[PAGE_GPIO_IN][1] = create_hint_label(hint, "KEY1:---");
    ui_ctx.hint_labels[PAGE_GPIO_IN][2] = create_hint_label(hint, "KEY2:---");
    ui_ctx.hint_labels[PAGE_GPIO_IN][3] = create_hint_label(hint, "KEY3:---");
    ui_ctx.hint_labels[PAGE_GPIO_IN][4] = create_hint_label(hint, "KEY4:---");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

// ==================== 页面6：GPIO输出监控 ====================
static void create_page_gpio_out(void)
{
    lv_obj_t *page = lv_obj_create(lv_scr_act());
    lv_obj_set_size(page, 480, 320);
    lv_obj_set_style_bg_color(page, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(page, 0, 0);
    lv_obj_set_style_pad_all(page, 0, 0);
    ui_ctx.pages[PAGE_GPIO_OUT] = page;

    // ---- 标题（24px） ----
    lv_obj_t *header = lv_obj_create(page);
    lv_obj_set_size(header, 480, 24);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, COLOR_DARK, 0);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_left(header, 10, 0);
    lv_obj_t *title = lv_label_create(header);
    lv_label_set_text(title, "GPIO Output");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_14, 0);

    // ---- 数据区域（不分区，7个输出，每行2个×4行） ----
    lv_obj_t *data_area = lv_obj_create(page);
    lv_obj_set_size(data_area, 480, 264);   // 高度自适应
    lv_obj_align(data_area, LV_ALIGN_TOP_MID, 0, 24);
    lv_obj_set_style_bg_color(data_area, COLOR_GRAY, 0);
    lv_obj_set_style_border_width(data_area, 0, 0);
    lv_obj_set_style_pad_all(data_area, 4, 0);
    lv_obj_set_style_pad_bottom(data_area, 10, 0);      // 底部留一点空间
    lv_obj_set_flex_flow(data_area, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(data_area, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);

    // 每行一个电机（M1/M2/M3）：方向/启动 两个LED
    const char *motor_names[3] = {"M1", "M2", "M3"};
    const char *sub_names[2]  = {"DIR", "RUN"};

    for (int m = 0; m < 3; m++) {
        lv_obj_t *flex = lv_obj_create(data_area);
        lv_obj_set_size(flex, 456, 50);
        lv_obj_set_style_bg_opa(flex, LV_OPA_0, 0);
        lv_obj_set_style_border_width(data_area, 2, 0);
        lv_obj_set_style_border_color(data_area, lv_color_hex(0xCCCCCC), 0);
        lv_obj_set_style_pad_all(flex, 0, 0);
        lv_obj_set_style_pad_bottom(flex, 2, 0);
        lv_obj_set_flex_flow(flex, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(flex, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        for (int s = 0; s < 2; s++) {
            char lbl[16];
            sprintf(lbl, "%s %s", motor_names[m], sub_names[s]);
            CREATE_LED_LABEL(flex, lbl, m * 2 + s, 0);
        }
    }

    // L0~L3 指示灯行
    lv_obj_t *led_row = lv_obj_create(data_area);
    lv_obj_set_size(led_row, 456, 50);
    lv_obj_set_style_bg_opa(led_row, LV_OPA_0, 0);
    lv_obj_set_style_border_width(data_area, 2, 0);
    lv_obj_set_style_border_color(data_area, lv_color_hex(0xCCCCCC), 0);
    lv_obj_set_style_pad_all(led_row, 0, 0);
    lv_obj_set_flex_flow(led_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(led_row, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    for (int i = 0; i < 4; i++) {
        char lbl[8];
        sprintf(lbl, "L%d", i);
        CREATE_LED_LABEL(led_row, lbl, 6 + i, 0);
    }

    // ---- 底部提示栏（32px） ----
    lv_obj_t *hint = create_hint_bar(page);
    lv_obj_set_size(hint, 480, 32);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_clean(hint);
    lv_obj_set_flex_flow(hint, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(hint, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    ui_ctx.hint_labels[PAGE_GPIO_OUT][0] = create_hint_label(hint, "KEY0:Switch");
    ui_ctx.hint_labels[PAGE_GPIO_OUT][1] = create_hint_label(hint, "KEY1:---");
    ui_ctx.hint_labels[PAGE_GPIO_OUT][2] = create_hint_label(hint, "KEY2:---");
    ui_ctx.hint_labels[PAGE_GPIO_OUT][3] = create_hint_label(hint, "KEY3:---");
    ui_ctx.hint_labels[PAGE_GPIO_OUT][4] = create_hint_label(hint, "KEY4:---");

    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
}

// ==================== 公共初始化 ====================
void ui_create_pages(void)
{
    create_page_main();
    create_page_param();
    create_page_fault();
    create_page_gpio_in();
    create_page_gpio_out();
}

void ui_init(void)
{
    memset(&ui_ctx, 0, sizeof(UI_Context_t));
    ui_create_pages();
    ui_ctx.current_page = PAGE_MAIN;
    lv_obj_clear_flag(ui_ctx.pages[PAGE_MAIN], LV_OBJ_FLAG_HIDDEN);
    ui_update_data();
}

