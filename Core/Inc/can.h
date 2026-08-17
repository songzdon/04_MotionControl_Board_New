/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file contains all the function prototypes for
  *          the can.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern CAN_HandleTypeDef hcan1;

/* USER CODE BEGIN Private defines */

// CAN状态定义
#define CAN_STATUS_NEW_DATA      (1 << 0)
#define CAN_STATUS_TX_AVAILABLE   (1 << 1)
#define CAN_STATUS_ERROR         (1 << 2)
#define CAN_STATUS_BUSOFF        (1 << 3)
#define CAN_STATUS_ERROR_PASSIVE  (1 << 4)

// CAN错误定义
#define CAN_ERROR_RX_OVERFLOW    (1 << 0)
#define CAN_ERROR_TX_OVERFLOW    (1 << 1)
#define CAN_ERROR_BIT_ERROR      (1 << 2)
#define CAN_ERROR_STUFF_ERROR    (1 << 3)
#define CAN_ERROR_CRC_ERROR      (1 << 4)
#define CAN_ERROR_FORM_ERROR      (1 << 5)

// CAN自检结果定义
#define CAN_TEST_INIT_FAILED     (1 << 0)
#define CAN_TEST_SEND_FAILED     (1 << 1)
#define CAN_TEST_ERROR           (1 << 2)
#define CAN_TEST_BUSOFF          (1 << 3)

// CAN测试消息ID定义
#define CAN_TEST_MESSAGE_ID      0x7FF
#define CAN_HEARTBEAT_ID         0x001
#define CAN_STATUS_ID           0x002
#define CAN_CONTROL_ID          0x003

// CAN1接收RX0中断使能
#define CAN1_RX0_INT_ENABLE		1

/* USER CODE END Private defines */

void MX_CAN1_Init(void);

/* USER CODE BEGIN Prototypes */
uint8_t CAN1_Mode_Init(uint32_t tsjw,uint32_t tbs2,uint32_t tbs1,uint16_t brp,uint32_t mode);
uint8_t CAN1_Send_Msg(uint8_t* msg,uint8_t len);
uint8_t CAN1_Receive_Msg(uint8_t *buf);
void CAN_Config(void);
uint8_t CAN1_GetRxCount(void);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

