/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
/* Includes ------------------------------------------------------------------*/
#include "can.h"
#include "stdio.h"
#include "string.h"
#include <stdint.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;

CAN_TxHeaderTypeDef	TxHeader;      //发送
CAN_RxHeaderTypeDef	RxHeader;      //接收

/* CAN接收环形缓冲区 */
#define CAN_RX_BUF_SIZE  32      /* 缓冲帧数，可根据总线负载调整 */
static uint8_t  can_rx_buf[CAN_RX_BUF_SIZE][8];
static uint8_t  can_rx_len[CAN_RX_BUF_SIZE];
static volatile uint8_t can_rx_head = 0;  /* 写指针（中断上下文） */
static volatile uint8_t can_rx_tail = 0;  /* 读指针（主循环） */

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 12;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* 配置CAN过滤器 */
  CAN_FilterTypeDef sFilterConfig;
  sFilterConfig.FilterBank = 0;
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  sFilterConfig.FilterIdHigh = 0x0000;
  sFilterConfig.FilterIdLow = 0x0000;
  sFilterConfig.FilterMaskIdHigh = 0x0000;
  sFilterConfig.FilterMaskIdLow = 0x0000;
  sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  sFilterConfig.FilterActivation = ENABLE;
  sFilterConfig.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动CAN外设 */
  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 激活CAN RX通知 */
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
    Error_Handler();
  }

  /* 设置默认发送头 */
  TxHeader.StdId = 0x123;
  TxHeader.ExtId = 0x123;
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.IDE = CAN_ID_STD;
  TxHeader.DLC = 8;
  TxHeader.TransmitGlobalTime = DISABLE;

  /* USER CODE END CAN1_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PB8     ------> CAN1_RX
    PB9     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_TX_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PB8     ------> CAN1_RX
    PB9     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8|GPIO_PIN_9);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_TX_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

//CAN初始化（模式/波特率可配）
uint8_t CAN1_Mode_Init(uint32_t tsjw,uint32_t tbs2,uint32_t tbs1,uint16_t brp,uint32_t mode)
{
    CAN_InitTypeDef		CAN1_InitConf = {0};
    CAN_FilterTypeDef  sFilterConfig;
	
    hcan1.Instance=CAN1;
	hcan1.Init = CAN1_InitConf;
    hcan1.Init.Prescaler=brp;
    hcan1.Init.Mode=mode;
    hcan1.Init.SyncJumpWidth=tsjw;
    hcan1.Init.TimeSeg1=tbs1;
    hcan1.Init.TimeSeg2=tbs2;
    hcan1.Init.TimeTriggeredMode=DISABLE;
    hcan1.Init.AutoBusOff=DISABLE;
    hcan1.Init.AutoWakeUp=DISABLE;
    hcan1.Init.AutoRetransmission=ENABLE;
    hcan1.Init.ReceiveFifoLocked=DISABLE;
    hcan1.Init.TransmitFifoPriority=DISABLE;
	
    if(HAL_CAN_Init(&hcan1)!=HAL_OK)
		return 1;
    
	sFilterConfig.FilterBank = 0;
	sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
	sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
	sFilterConfig.FilterIdHigh = 0x0000;
	sFilterConfig.FilterIdLow = 0x0000;
	sFilterConfig.FilterMaskIdHigh = 0x0000;
	sFilterConfig.FilterMaskIdLow = 0x0000;
	sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
	sFilterConfig.FilterActivation = ENABLE;
	sFilterConfig.SlaveStartFilterBank = 14;

	if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_CAN_Start(&hcan1) != HAL_OK)
	{
		while(1)
		{
		}
	}

	if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
	{
		while(1)
		{
		}
	} 

	TxHeader.StdId = 0x123;
	TxHeader.ExtId = 0x123;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.DLC = 8;
	TxHeader.TransmitGlobalTime = DISABLE;
	
    return 0;
}

//can发送一组数据(标准帧,数据帧)
uint8_t CAN1_Send_Msg(uint8_t* msg,uint8_t len)
{	
	uint8_t i=0;
	uint32_t TxMailbox;
	uint8_t message[8];
    
	for(i=0; i<len && i<8; i++)
	{
		message[i]=msg[i];
	}
    
    uint32_t timeout = 100;
    while(HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0 && timeout--)
    {
    }
    
    if(timeout == 0)
    {
        printf("Send timeout: TX mailbox not free\r\n");
        return 1;
    }
    
    if(HAL_CAN_AddTxMessage(&hcan1, &TxHeader, message, &TxMailbox) != HAL_OK)
	{
        printf("Send failed: HAL_CAN_AddTxMessage error\r\n");
		return 2;
	}
    
    return 0;
}

/**
 * @brief  从接收缓冲区读取一帧CAN数据
 */
uint8_t CAN1_Receive_Msg(uint8_t *buf)
{
    if(can_rx_head == can_rx_tail)
    {
        return 0;
    }
    
    uint8_t len = can_rx_len[can_rx_tail];
    memcpy(buf, can_rx_buf[can_rx_tail], len);
    
    can_rx_tail = (can_rx_tail + 1) % CAN_RX_BUF_SIZE;
    
    return len;
}

void CAN_Config(void)
{
	static uint8_t can_initialized = 0;
	if(!can_initialized)
	{
		if(CAN1_Mode_Init(CAN_SJW_1TQ,CAN_BS2_6TQ,CAN_BS1_7TQ,6,CAN_MODE_LOOPBACK) == 0)
		{
			can_initialized = 1;
			printf("CAN initialized successfully in loopback mode.\r\n");
		}
		else
		{
			printf("CAN initialization failed!\r\n");
		}
	}
}

// 打印CAN状态信息
void CAN_PrintStatus(void)
{
	uint32_t fifo_level = CAN1_GetRxCount();
	uint32_t tx_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
	uint32_t error = HAL_CAN_GetError(&hcan1);
	
	printf("CAN Status - RX FIFO: %lu, TX Free: %lu, Error: 0x%lX\r\n", (unsigned long)fifo_level, (unsigned long)tx_level, (unsigned long)error);
	
	if(hcan1.Init.Mode == CAN_MODE_LOOPBACK)
	{
		printf("CAN Mode: LOOPBACK\r\n");
	}
	else if(hcan1.Init.Mode == CAN_MODE_NORMAL)
	{
		printf("CAN Mode: NORMAL\r\n");
	}
	else
	{
		printf("CAN Mode: UNKNOWN\r\n");
	}
	
	if(error != HAL_CAN_ERROR_NONE)
	{
		printf("CAN Error detected, attempting recovery...\r\n");
		HAL_CAN_DeInit(&hcan1);
		HAL_CAN_Init(&hcan1);
		HAL_CAN_Start(&hcan1);
		HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
		printf("CAN recovery completed.\r\n");
	}
}

// CAN测试函数（简化版）
void CAN_Test(void)
{
	uint8_t i;
	uint8_t test_data[8];
	uint8_t received_data[8];
	uint8_t result;
    
	for(i = 0; i < 8; i++)
	{
		test_data[i] = i;
	}
	
	result = CAN1_Send_Msg(test_data, 8);
	if(result)
	{
		return;
	}
	
	int wait_count = 0;
	while(wait_count < 20)
	{
		uint32_t fifo_level = CAN1_GetRxCount();
		if(fifo_level > 0)
		{
			break;
		}
		wait_count++;
	}
	
	result = CAN1_Receive_Msg(received_data);
	if(result == 8)
	{
		uint8_t match = 1;
		for(i = 0; i < 8; i++)
		{
			if(received_data[i] != test_data[i])
			{
				match = 0;
				break;
			}
		}
		if(!match)
		{
			printf("CAN Test FAILED\n");
		}
	}
}

/**
 * @brief  CAN FIFO0消息挂起中断回调
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if(hcan->Instance == CAN1)
    {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        
        if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            uint8_t next_head = (can_rx_head + 1) % CAN_RX_BUF_SIZE;
            
            if(next_head != can_rx_tail)
            {
                if(rx_header.RTR == CAN_RTR_DATA)
                {
                    can_rx_len[can_rx_head] = rx_header.DLC;
                    memcpy(can_rx_buf[can_rx_head], rx_data, rx_header.DLC);
                    can_rx_head = next_head;
                }
            }
        }
    }
}

/**
 * @brief  查询接收缓冲区待读帧数
 */
uint8_t CAN1_GetRxCount(void)
{
    return (can_rx_head - can_rx_tail + CAN_RX_BUF_SIZE) % CAN_RX_BUF_SIZE;
}

/* USER CODE END 1 */

