/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : key.c
  * @brief          : 按键驱动模块实现 - 非阻塞式扫描和状态机消抖
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no software comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "key.h"
#include <stdio.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* 按键配置 */
static KeyConfig_t key_config = {
    .scan_interval = KEY_SCAN_INTERVAL,
    .debounce_time = KEY_DEBOUNCE_TIME,
    .long_press_time = KEY_LONG_PRESS_TIME,
    .double_click_time = KEY_DOUBLE_CLICK_TIME,
    .key_count = NUM_KEYS
};

/* 按键事件处理函数指针 */
static KeyEventHandler_t key_event_handler = NULL;

/* 按键状态统计 */
static uint8_t total_pressed_keys = 0;
static uint8_t total_key_events = 0;

/* 上次扫描时间 */
static uint32_t last_scan_time = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* 用户代码：私有函数声明 */

/* USER CODE END PFP */

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  初始化按键模块
 * @retval None
 */
void KEY_Init(void)
{
    uint8_t i;
    
    /* 初始化按键配置 */
    for(i = 0; i < key_config.key_count; i++)
    {
        key_config.keys[i].id = i;
        key_config.keys[i].state = KEY_STATE_IDLE;
        key_config.keys[i].press_time = 0;
        key_config.keys[i].last_press_time = 0;
        key_config.keys[i].last_release_time = 0;
        key_config.keys[i].press_count = 0;
        key_config.keys[i].pressed = false;
        key_config.keys[i].event = KEY_EVENT_NONE;
        key_config.keys[i].event_processed = true;
    }
    
    /* 初始化统计信息 */
    total_pressed_keys = 0;
    total_key_events = 0;
    last_scan_time = HAL_GetTick();
    
    printf("Key module initialized with %d keys\n", key_config.key_count);
}

/**
 * @brief  处理按键扫描（非阻塞）
 * @retval None
 */
void KEY_Process(void)
{
    uint8_t i;
    uint32_t current_time = HAL_GetTick();
    bool physical_state;
    
    /* 检查是否达到扫描间隔 */
    if((current_time - last_scan_time) < key_config.scan_interval)
    {
        return;
    }
    
    last_scan_time = current_time;
    
    /* 扫描所有按键 */
    total_pressed_keys = 0;
    
    for(i = 0; i < key_config.key_count; i++)
    {
        /* 获取按键物理状态 */
        physical_state = KEY_GetPhysicalState(i);
        
        /* 状态机处理 */
        switch(key_config.keys[i].state)
        {
            case KEY_STATE_IDLE:
                if(physical_state)
                {
                    /* 检测到按下，进入按下消抖状态 */
                    key_config.keys[i].state = KEY_STATE_DEBOUNCE_PRESSED;
                    key_config.keys[i].press_time = current_time;
                }
                break;
                
            case KEY_STATE_DEBOUNCE_PRESSED:
                if(physical_state)
                {
                    /* 按下持续，确认按下 */
                    key_config.keys[i].state = KEY_STATE_PRESSED;
                    key_config.keys[i].pressed = true;
                    
                    if( (current_time - key_config.keys[i].last_release_time) >= key_config.double_click_time )
                    {
                        /* 不是双击，重置按下计数 */
                        key_config.keys[i].press_count = 0;
                    }

                    key_config.keys[i].press_count++;
                    /* 产生按下事件 */
                    if(key_config.keys[i].press_count == 1)
                    {
                        key_config.keys[i].event = KEY_EVENT_PRESS;
                        key_config.keys[i].event_processed = false;
                        total_key_events++;
                    }
                    else if(key_config.keys[i].press_count == 2)
                    {
                        key_config.keys[i].event = KEY_EVENT_DOUBLE_PRESS;
                        key_config.keys[i].event_processed = false;
                        total_key_events++;
                        key_config.keys[i].press_count = 0;
                    }
                }
                else
                {
                    /* 消抖期间释放，返回空闲状态 */
                    key_config.keys[i].state = KEY_STATE_IDLE;
                }
                break;
                
            case KEY_STATE_PRESSED:
                if(physical_state)
                {
                    /* 检查是否长按 */
                    if((current_time - key_config.keys[i].press_time) >= key_config.long_press_time)
                    {
                        key_config.keys[i].event = KEY_EVENT_LONG_PRESS;
                        key_config.keys[i].event_processed = false;
                        total_key_events++;
                    }
                }
                else
                {
                    /* 检测到释放，进入释放消抖状态 */
                    key_config.keys[i].state = KEY_STATE_DEBOUNCE_RELEASE;
                }
                break;
                
            case KEY_STATE_DEBOUNCE_RELEASE:
                if(!physical_state)
                {
                    /* 释放持续，确认释放 */
                    key_config.keys[i].state = KEY_STATE_IDLE;
                    key_config.keys[i].pressed = false;
                    key_config.keys[i].last_release_time = current_time;

                    /* 产生释放事件 */
                    key_config.keys[i].event = KEY_EVENT_RELEASE;
                    key_config.keys[i].event_processed = false;
                    total_key_events++;
                }
                else
                {
                    /* 消抖期间再次按下，重新进入按下消抖状态 */
                    key_config.keys[i].state = KEY_STATE_DEBOUNCE_PRESSED;
                }
                break;
                
            default:
                /* 未知状态，重置为空闲状态 */
                key_config.keys[i].state = KEY_STATE_IDLE;
                break;
        }
        
        /* 统计按下按键数量 */
        if(key_config.keys[i].pressed)
        {
            total_pressed_keys++;
        }
    }
    
    /* 处理按键事件 */
    if(key_event_handler != NULL)
    {
        for(i = 0; i < key_config.key_count; i++)
        {
            if(!key_config.keys[i].event_processed && key_config.keys[i].event != KEY_EVENT_NONE)
            {
                key_event_handler(key_config.keys[i].id, key_config.keys[i].event);
                key_config.keys[i].event_processed = true;
                key_config.keys[i].event = KEY_EVENT_NONE;
            }
        }
    }
}

/**
 * @brief  设置按键事件处理函数
 * @param  handler: 事件处理函数指针
 * @retval None
 */
void KEY_SetEventHandler(KeyEventHandler_t handler)
{
    key_event_handler = handler;
}

/**
 * @brief  获取按键状态
 * @param  key_id: 按键ID (0-4)
 * @param  state: 按键状态指针
 * @param  pressed: 按下状态指针
 * @retval None
 */
void KEY_GetState(uint8_t key_id, KeyState_t* state, bool* pressed)
{
    if(key_id < key_config.key_count)
    {
        if(state != NULL)
        {
            *state = (KeyState_t)key_config.keys[key_id].state;
        }
        if(pressed != NULL)
        {
            *pressed = key_config.keys[key_id].pressed;
        }
    }
}

/**
 * @brief  清除按键事件
 * @param  key_id: 按键ID (0-4)
 * @retval None
 */
void KEY_ClearEvent(uint8_t key_id)
{
    if(key_id < key_config.key_count)
    {
        key_config.keys[key_id].event = KEY_EVENT_NONE;
        key_config.keys[key_id].event_processed = true;
    }
}

/**
 * @brief  获取按键按下次数
 * @param  key_id: 按键ID (0-4)
 * @retval uint8_t: 按下次数
 */
uint8_t KEY_GetPressCount(uint8_t key_id)
{
    if(key_id < key_config.key_count)
    {
        return key_config.keys[key_id].press_count;
    }
    return 0;
}

/**
 * @brief  获取按键按下时间
 * @param  key_id: 按键ID (0-4)
 * @retval uint32_t: 按下时间(ms)
 */
uint32_t KEY_GetPressTime(uint8_t key_id)
{
    if(key_id < key_config.key_count)
    {
        return (HAL_GetTick() - key_config.keys[key_id].press_time);
    }
    return 0;
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief  获取按键物理状态（根据硬件配置）
 * @param  key_id: 按键ID (0-4)
 * @retval true: 按下, false: 释放
 */
bool KEY_GetPhysicalState(uint8_t key_id)
{
    bool state = false;
    
    switch(key_id)
    {
        case 0: // KEY0
            state = (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET);
            break;
        case 1: // KEY1
            state = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);
            break;
        case 2: // KEY2
            state = (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET);
            break;
        case 3: // KEY3
            state = (HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin) == GPIO_PIN_RESET);
            break;
        case 4: // KEY4
            state = (HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin) == GPIO_PIN_RESET);
            break;
        default:
            state = false;
            break;
    }
    
    return state;
}

/* USER CODE BEGIN 1 */

/**
 * @brief  获取按键事件（用户接口）
 * @param  key_id: 按键ID (0-4)
 * @retval KeyEvent_t: 按键事件
 */
KeyEvent_t KEY_GetEvent(uint8_t key_id)
{
    if(key_id < key_config.key_count)
    {
        KeyEvent_t event = key_config.keys[key_id].event;
        key_config.keys[key_id].event = KEY_EVENT_NONE;
        return event;
    }
    return KEY_EVENT_NONE;
}


/**
 * @brief  获取所有按键状态统计
 * @param  total_pressed: 总按下数
 * @param  total_events: 总事件数
 * @retval None
 */
void KEY_GetStatistics(uint8_t* total_pressed, uint8_t* total_events)
{
    if(total_pressed != NULL)
    {
        *total_pressed = total_pressed_keys;
    }
    if(total_events != NULL)
    {
        *total_events = total_key_events;
    }
}

/* USER CODE END 1 */