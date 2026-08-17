#ifndef UI_H
#define UI_H

#include "lvgl.h"
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

// ==================== 颜色定义（所有文件共用） ====================
#define COLOR_GREEN     lv_color_hex(0x4CAF50)
#define COLOR_YELLOW    lv_color_hex(0xFFC107)
#define COLOR_RED       lv_color_hex(0xF44336)
#define COLOR_BLUE      lv_color_hex(0x2196F3)
#define COLOR_DARK      lv_color_hex(0x1A237E)
#define COLOR_GRAY      lv_color_hex(0xEBEEF0)
#define COLOR_WHITE     lv_color_hex(0xFFFFFF)
#define COLOR_DARKGRAY  lv_color_hex(0x333333)
#define COLOR_LIGHTGRAY lv_color_hex(0xAAAAAA)
#define COLOR_LIGHTBLUE lv_color_hex(0xE3F2FD)
#define COLOR_LIGHTRED  lv_color_hex(0xFFEBEE)

// ==================== 页面枚举 ====================
typedef enum {
    PAGE_MAIN = 0,
    PAGE_PARAM,
    PAGE_FAULT,
    PAGE_GPIO_IN,       // 输入GPIO监控
    PAGE_GPIO_OUT,      // 输出GPIO监控
    PAGE_COUNT
} PageIndex_t;

// ==================== 系统参数结构体 ====================
typedef struct {
    uint16_t center_distance;      // 归中行程 (mm)
    uint16_t door_speed;           // 开门速度 (PPS)
    uint16_t door_close_speed;     // 关门速度 (PPS)
    uint16_t acceleration;         // 加减速度 (PPS/s)
    uint16_t door_open_pos;        // 开门到位位置 (mm)
    uint16_t center_push_speed;    // 归中推出速度 (PPS)
    uint16_t home_search_speed;    // 归中回零速度 (PPS)
    uint16_t center_direction;     // 归中推出方向 (0=反向推出, 1=正向推出)
    uint16_t motor1_max_speed;     // M1 最大速度 (PPS)
    uint16_t motor2_max_speed;     // M2 最大速度 (PPS)
    uint16_t motor3_max_speed;     // M3 最大速度 (PPS)
} SystemParams_t;

/* 参数页可调项数量 */
#define UI_PARAM_COUNT  11

// ==================== UI 全局上下文 ====================
typedef struct {
    lv_obj_t *pages[PAGE_COUNT];
    PageIndex_t current_page;

    // ---- 页面1：主监控 ----
    // 顶部状态
    lv_obj_t *main_state_led;
    lv_obj_t *main_state_label;
    lv_obj_t *main_estop_led;
    lv_obj_t *main_estop_label;
    lv_obj_t *main_fault_led;
    lv_obj_t *main_fault_label;
    lv_obj_t *main_uptime_label;    // 系统运行时长

    // 位置数据 + 进度条
    lv_obj_t *main_pos1_label;
    lv_obj_t *main_pos2_label;
    lv_obj_t *main_pos3_label;
    lv_obj_t *main_bar1;
    lv_obj_t *main_bar2;
    lv_obj_t *main_bar3;

    // 速度数据
    lv_obj_t *main_speed1_label;
    lv_obj_t *main_speed2_label;
    lv_obj_t *main_speed3_label;

    // 门状态 LED + 标签（无图标）
    lv_obj_t *main_door1_led;
    lv_obj_t *main_door1_label;
    lv_obj_t *main_door2_led;
    lv_obj_t *main_door2_label;

    // ---- 页面2：参数调整 ----
    lv_obj_t *param_labels[UI_PARAM_COUNT];
    lv_obj_t *param_values[UI_PARAM_COUNT];
    lv_obj_t *param_save_msg;
    uint8_t param_selected;
    uint32_t save_msg_tick;          // 保存提示时间戳

    // ---- 页面3：故障诊断 ----
    lv_obj_t *fault_current_code;
    lv_obj_t *fault_current_desc;

    // ---- 页面4：GPIO输入监控 ----
    lv_obj_t *gpio_in_leds[16];
    lv_obj_t *gpio_in_labels[16];

    // ---- 页面5：GPIO输出监控 ----
    // 10个LED：M1/M2/M3 各(方向/启动) + L0~L3
    lv_obj_t *gpio_out_leds[10];
    lv_obj_t *gpio_out_labels[10];

    // 底部提示栏标签（每页对应KEY0~KEY4）
    lv_obj_t *hint_labels[PAGE_COUNT][NUM_KEYS];

    // 系统参数
    SystemParams_t params;

} UI_Context_t;

// ==================== 外部引用 ====================
extern UI_Context_t ui_ctx;

// ==================== 公共函数 ====================
void ui_init(void);
void ui_switch_page(PageIndex_t page);
void ui_update_data(void);
void ui_key_event(uint8_t key_id, bool pressed);

// 参数操作
void ui_param_select_next(void);
void ui_param_save(void);
void ui_param_decrease(void);
void ui_param_increase(void);

SystemParams_t* ui_get_params(void);

#endif