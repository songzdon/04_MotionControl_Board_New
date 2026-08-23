#ifndef UI_THEME_H
#define UI_THEME_H

#include "lvgl.h"

/* ==================== 颜色定义（保留现有浅色工业风） ==================== */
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
#define COLOR_ORANGE    lv_color_hex(0xF2994A)
#define COLOR_DIM       lv_color_hex(0x9E9E9E)

/* ==================== 尺寸规范（480x320） ==================== */
#define UI_SCREEN_W      480
#define UI_SCREEN_H      320
#define UI_HEADER_H      36
#define UI_HINT_H        36

/* ==================== 字体规范 ==================== */
#define UI_FONT_TINY     &lv_font_montserrat_12
#define UI_FONT_BODY     &lv_font_montserrat_14
#define UI_FONT_TITLE    &lv_font_montserrat_14

/*
 * 页面根对象统一样式：全屏、灰底、无边框、禁止滚动
 */
#define UI_APPLY_PAGE_BG(page) do { \
    lv_obj_set_size((page), UI_SCREEN_W, UI_SCREEN_H); \
    lv_obj_set_style_bg_color((page), COLOR_GRAY, 0); \
    lv_obj_set_style_border_width((page), 0, 0); \
    lv_obj_set_style_pad_all((page), 0, 0); \
    lv_obj_clear_flag((page), LV_OBJ_FLAG_SCROLLABLE); \
} while(0)

#endif /* UI_THEME_H */
