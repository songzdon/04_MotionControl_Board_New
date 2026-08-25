#ifndef __UI_POPUP_H__
#define __UI_POPUP_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "lvgl.h"

/* 弹窗类型 */
typedef enum {
    POPUP_TYPE_MANUAL_HOMING = 0,
    POPUP_TYPE_COUNT
} PopupType_t;

/* 弹窗配置 */
typedef struct {
    const char *title;
    const char *message;
    bool allow_manual_dismiss;  // 是否允许手动关闭
} PopupConfig_t;

/* ===================== 弹窗控制接口 ===================== */

/**
 * @brief  初始化弹窗系统
 * @retval None
 */
void UI_Popup_Init(void);

/**
 * @brief  显示指定类型的弹窗
 * @param  type: 弹窗类型
 * @retval None
 */
void UI_Popup_Show(PopupType_t type);

/**
 * @brief  隐藏当前弹窗
 * @retval None
 */
void UI_Popup_Hide(void);

/**
 * @brief  检查弹窗是否正在显示
 * @retval true=显示中, false=未显示
 */
bool UI_Popup_IsVisible(void);

/**
 * @brief  处理弹窗的按键事件（由输入系统调用）
 * @param  key_id: 按键ID (0=KEY0)
 * @retval true=已处理, false=未处理
 */
bool UI_Popup_HandleInput(uint8_t key_id);

/**
 * @brief  弹窗系统主任务（应在主循环中调用）
 * @retval None
 */
void UI_Popup_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* __UI_POPUP_H__ */