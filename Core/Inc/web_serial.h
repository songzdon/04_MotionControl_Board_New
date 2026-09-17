/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    web_serial.h
  * @brief   网页上位机串口(USART2)通信模块 - Web Serial 协议
  *
  *          分工（串口分流）：
  *          - USART1 = 调试串口：printf 日志输出 + ATK 帧命令输入（见 usart.c）
  *          - USART2 = 网页上位机：遥测(10Hz JSON) / 参数 / 日志镜像 / ack
  *
  *          功能（本模块仅用 USART2）：
  *          - 下行：遥测(10Hz JSON) / 参数 / 日志镜像 / ack，全部发到 USART2
  *          - 上行：网页文本命令由 USART2 Shell 命令表处理（权限校验一致）
  *
  *          协议（JSON Lines，每行一个 JSON）：
  *          - MCU -> 网页：telemetry / params / params_all / log / ack / hello 帧
  *          - 网页 -> MCU：文本命令（与 Shell 相同）+ list_params / get_params / save_params
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __WEB_SERIAL_H__
#define __WEB_SERIAL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 初始化网页串口模块（须在 MX_USART2_UART_Init 之后调用）
 */
void WebSerial_Init(void);

/**
 * @brief 周期调用（建议 100ms / 10Hz）：推送遥测状态帧
 */
void WebSerial_PushTelemetry(void);

/**
 * @brief 推送参数帧（11 项运动参数，短名 key）
 */
void WebSerial_PushParams(void);

/**
 * @brief 枚举全部参数帧（get_params 命令调用，key 为十六进制 id）
 */
void WebSerial_ListParams(void);

/**
 * @brief 保存 11 项运动参数（save_params 命令调用）
 * @param argc 参数个数（含命令名）
 * @param argv 参数数组（argv[1..11] 为 11 个值）
 */
void WebSerial_SaveParams(int argc, char** argv);

/**
 * @brief 发送数据到网页串口（USART2，TX 环形缓冲，中断发送）
 * @param data 数据指针
 * @param len  数据长度
 * @note  仅网页遥测/参数/日志/ack 使用；printf 已分流到 USART1，不走本接口
 */
void WebSerial_Send(const char* data, uint16_t len);

/**
 * @brief USART2 发送完成回调（继续喂 TX 环形缓冲）
 */
void WebSerial_OnTxDone(void);

/**
 * @brief USART2 接收字节回调（中断上下文，仅作字节缓存，极短）
 * @param ch 收到的字节
 * @note  由 HAL_UART_RxCpltCallback 的 USART2 分支调用；
 *        命令解析与执行在主循环的 WebSerial_ProcessRx() 中完成
 */
void WebSerial_OnRxByte(uint8_t ch);

/**
 * @brief 处理网页上行命令（主循环周期调用）
 * @note  从接收环形缓冲取出完整行（\n/\r 结尾）交给命令处理器；
 *        必须在主循环调用，切勿放入中断（命令含 Flash 擦写）
 */
void WebSerial_ProcessRx(void);

/**
 * @brief 日志镜像钩子（由 log_system 的 Log_Output 调用，弱函数强实现）
 * @param line 完整日志行（[级别][模块][时间] 消息\r\n）
 */
void Log_WebMirror(const char* line);

#ifdef __cplusplus
}
#endif

#endif /* __WEB_SERIAL_H__ */
