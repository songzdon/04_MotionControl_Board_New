#ifndef UI_COMMON_H
#define UI_COMMON_H

#include "lvgl.h"
#include "drone_door_fsm.h"
#include <stdint.h>

/* 状态 → 颜色 */
lv_color_t UI_StateColor(SystemState_t state);
/* 速度 → 颜色 */
lv_color_t UI_SpeedColor(uint32_t pps);
/* 故障码 → 描述 */
const char* UI_FaultDescription(uint16_t code);
/* LED 控件创建/设置 */
lv_obj_t* UI_LedCreate(lv_obj_t *parent, lv_color_t color, lv_coord_t size);
void UI_SetLed(lv_obj_t *led, lv_color_t color, uint8_t bright);
/* 文本控件创建 */
lv_obj_t* UI_LabelCreate(lv_obj_t *parent, const char *text, lv_color_t color);
/* 底部提示栏 */
lv_obj_t* UI_HintBarCreate(lv_obj_t *parent);
lv_obj_t* UI_HintLabelCreate(lv_obj_t *parent, const char *text);
/* 位置/速度换算（与 motion_alg 系数一致） */
int64_t UI_PosToMm(uint8_t hw_axis, int64_t pulse);
uint32_t UI_PpsToMms(uint8_t hw_axis, uint32_t pps);

#endif /* UI_COMMON_H */
