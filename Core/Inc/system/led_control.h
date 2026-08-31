#ifndef __LED_CONTROL_H
#define __LED_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/**
  * @brief  设置所有LED状态
  * @param  state: 0=全部熄灭, 1=全部点亮
  * @retval None
  */
void LED_SetAll(uint8_t state);

/**
  * @brief  更新LED指示状态（周期调用，建议50ms间隔）
  * @note   根据系统状态自动更新LED0~LED3的亮灭/闪烁模式
  * @retval None
  */
void LED_Update(void);

void SafetyLight_Update(void);

/**
 * @brief  获取指定LED的当前电平状态
 * @param  led_num: LED编号 (0-3)
 * @retval true: 点亮, false: 熄灭
 */
bool LED_GetState(uint8_t led_num);
#endif /* __LED_CONTROL_H */