#ifndef UI_INPUT_H
#define UI_INPUT_H

#include "lvgl.h"
#include <stdint.h>
#include <stdbool.h>

/* 输入来源（当前仅物理按键，无触摸） */
typedef enum {
    INPUT_SRC_KEY = 0
} InputSource_t;

/* 统一输入事件类型 */
typedef enum {
    INPUT_EVT_KEY_PRESS = 0,
    INPUT_EVT_KEY_RELEASE
} InputEventType_t;

typedef struct {
    InputSource_t    src;
    InputEventType_t type;
    uint8_t          key_id;   /* KEY0~KEY4 */
} InputEvent_t;

void Input_Init(void);
/* 由 system_control.c 的 KEY_EventHandler 调用，将 KeyEvent_t 映射为统一输入 */
void Input_OnKeyEvent(uint8_t key_id, uint8_t key_event);

#endif /* UI_INPUT_H */
