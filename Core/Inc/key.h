/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : key.h
  * @brief          : 按键驱动模块 - 支持非阻塞式扫描和状态机消抖
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no software comes not with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __KEY_H__
#define __KEY_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* 按键状态枚举 */
typedef enum {
    KEY_STATE_IDLE = 0,          // 空闲状态
    KEY_STATE_PRESSED,          // 按下状态
    KEY_STATE_DEBOUNCE_PRESSED, // 按下消抖状态
    KEY_STATE_RELEASED,         // 释放状态
    KEY_STATE_DEBOUNCE_RELEASE  // 释放消抖状态
} KeyState_t;

/* 按键状态数量 */
#define KEY_STATE_COUNT 5

/* 按键事件枚举 */
typedef enum {
    KEY_EVENT_NONE = 0,         // 无事件
    KEY_EVENT_PRESS,           // 按下事件
    KEY_EVENT_RELEASE,         // 释放事件
    KEY_EVENT_LONG_PRESS,      // 长按事件
    KEY_EVENT_DOUBLE_PRESS     // 双击事件
} KeyEvent_t;

/* 按键结构体 */
typedef struct {
    uint8_t id;                 // 按键ID (0-4)
    uint16_t pin;               // 按键引脚
    uint16_t port;              // 按键端口
    uint8_t exti_line;          // 中断线
    uint8_t state;              // 当前状态
    uint32_t press_time;        // 按下时间计数
    uint32_t last_press_time;   // 最后按下时间
    uint32_t last_release_time; // 最后释放时间
    uint8_t press_count;        // 按下计数（用于检测双击）
    bool pressed;               // 当前按下状态
    KeyEvent_t event;           // 按键事件
    bool event_processed;       // 事件是否已处理
} Key_t;

/* 按键配置结构体 */
typedef struct {
    uint8_t scan_interval;      // 扫描间隔 (ms)
    uint16_t debounce_time;     // 消抖时间 (ms)
    uint16_t long_press_time;    // 长按时间 (ms)
    uint16_t double_click_time; // 双击间隔时间 (ms)
    uint8_t key_count;          // 按键数量
    Key_t keys[NUM_KEYS];       // 按键数组
} KeyConfig_t;

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* 按键扫描间隔 (ms) */
#define KEY_SCAN_INTERVAL           10

/* 消抖时间 (ms) */
#define KEY_DEBOUNCE_TIME         10

/* 长按时间 (ms) */
#define KEY_LONG_PRESS_TIME       1000

/* 双击间隔时间 (ms) */
#define KEY_DOUBLE_CLICK_TIME     500

/* 用户自定义按键事件处理函数类型 */
typedef void (*KeyEventHandler_t)(uint8_t key_id, KeyEvent_t event);

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void KEY_Init(void);
void KEY_Process(void);
void KEY_SetEventHandler(KeyEventHandler_t handler);
void KEY_GetState(uint8_t key_id, KeyState_t* state, bool* pressed);
void KEY_ClearEvent(uint8_t key_id);
uint8_t KEY_GetPressCount(uint8_t key_id);
uint32_t KEY_GetPressTime(uint8_t key_id);

/* USER CODE BEGIN EFP */

/**
 * @brief  获取按键物理状态
 * @param  key_id: 按键ID (0-4)
 * @retval true: 按下, false: 释放
 */
bool KEY_GetPhysicalState(uint8_t key_id);

/**
 * @brief  获取按键事件
 * @param  key_id: 按键ID (0-4)
 * @retval KeyEvent_t: 按键事件
 */
KeyEvent_t KEY_GetEvent(uint8_t key_id);

/**
 * @brief  强制设置按键状态（用于测试）
 * @param  key_id: 按键ID (0-4)
 * @param  state: 按键状态
 * @retval None
 */
void KEY_SetTestState(uint8_t key_id, bool state);

/**
 * @brief  获取所有按键状态统计
 * @param  total_pressed: 总按下数
 * @param  total_events: 总事件数
 * @retval None
 */
void KEY_GetStatistics(uint8_t* total_pressed, uint8_t* total_events);

/* USER CODE END EFP */

#ifdef __cplusplus
}
#endif

#endif /*__ KEY_H__ */