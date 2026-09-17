/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "stdio.h"
#include "string.h"
#include <stdint.h>
#include "web_serial.h"

// 重定向标准输出到调试串口 USART1（分流：USART1=调试/printf，USART2=网页遥测）
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 10);
    return ch;
}

// 重定向标准输入到串口
int fgetc(FILE *f)
{
    uint8_t ch;
    HAL_UART_Receive(&huart1, &ch, 1, 0xFFFFFFFF);
    return ch;
}

// 接收缓冲区尾指针
uint16_t USART1_RX_tail = 0;

// 重定向标准输入输出
int _write(int file, char *ptr, int len)
{
    int i;
    for (i = 0; i < len; i++)
    {
        HAL_UART_Transmit(&huart1, (uint8_t *)(ptr + i), 1, 10);
    }
    return len;
}

int _read(int file, char *ptr, int len)
{
    HAL_UART_Receive(&huart1, (uint8_t *)ptr, 1, 0xFFFFFFFF);
    return 1;
}

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// 接收缓冲区定义
uint8_t USART1_RX_BUF[USART1_REC_LEN];     //接收缓冲,最大USART_REC_LEN个字节.
uint16_t USART1_RX_STA=0;       //接收状态标记
uint8_t aRxBuffer[RXBUFFERSIZE];//HAL库使用的串口接收缓冲
uint8_t aRxBuffer2[RXBUFFERSIZE];//USART2接收缓冲(网页上位机)

// 发送缓冲区定义
#define TX_BUFFER_SIZE 256
uint8_t txBuffer[TX_BUFFER_SIZE];
volatile uint16_t txHead = 0;
volatile uint16_t txTail = 0;

/* USER CODE END PV */

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动接收中断 */
  if(HAL_UART_Receive_IT(&huart1, (uint8_t *)aRxBuffer, 1) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/* USART2 init function (网页上位机 Web Serial: PD5=TX / PD6=RX) */

void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动接收中断 */
  if(HAL_UART_Receive_IT(&huart2, (uint8_t *)aRxBuffer2, 1) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**USART2 GPIO Configuration
    PD5     ------> USART2_TX
    PD6     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/**
 * @brief  发送字符串到串口
 */
void USART_SendString(const char* str)
{
    uint16_t len = strlen(str);
    uint16_t i = 0;

    for(i = 0; i < len; i++)
    {
        txBuffer[txHead] = str[i];
        txHead = (txHead + 1) % TX_BUFFER_SIZE;
    }

    if(HAL_UART_GetState(&huart1) == HAL_UART_STATE_READY)
    {
        HAL_UART_Transmit_IT(&huart1, &txBuffer[txTail], 1);
    }
}

/**
 * @brief  检查是否有新数据可读
 */
uint8_t USART_HasData(void)
{
    return (USART1_RX_STA & 0x8000) != 0;
}

/**
 * @brief  计算新数据长度
 */
uint16_t USART_GetDataLength(void)
{
    return USART1_RX_STA & 0x3fff;
}

/**
 * @brief  清除接收完成标志
 */
void USART_ClearDataLength(void)
{
    USART1_RX_STA = 0;
    memset(USART1_RX_BUF, 0, USART1_REC_LEN);
}

/**
 * @brief  获取一个字符
 */
uint8_t USART_GetChar(void)
{
    uint8_t ch = 0;

    if(USART_HasData())
    {
        ch = USART1_RX_BUF[USART1_RX_tail];
        USART1_RX_tail = (USART1_RX_tail + 1) % USART1_REC_LEN;
    }

    return ch;
}

/**
 * @brief  USART1接收完成回调函数
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance==USART1)
	{
    HAL_UART_Receive_IT(&huart1, &aRxBuffer[0], 1);

		if((USART1_RX_STA&0x8000)==0)//接收未完成
		{
			if(USART1_RX_STA&0x4000)//接收到了0x0d
			{
				if(aRxBuffer[0]!=0x0a)USART1_RX_STA=0;//接收错误,重新开始
				else USART1_RX_STA|=0x8000;	//接收完成了
			}
			else //还没收到0X0D
			{
				if(aRxBuffer[0]==0x0d)USART1_RX_STA|=0x4000;
				else
				{
					USART1_RX_BUF[USART1_RX_STA&0X3FFF]=aRxBuffer[0] ;
					USART1_RX_STA++;
					if(USART1_RX_STA>(USART1_REC_LEN-1))USART1_RX_STA=0;//接收数据错误,重新开始接收
				}
			}
		}
	}
	else if(huart->Instance==USART2)
	{
		/* 网页串口(USART2)接收：重启接收中断，数据交由 WebSerial 处理 */
		HAL_UART_Receive_IT(&huart2, &aRxBuffer2[0], 1);
		WebSerial_OnRxByte(aRxBuffer2[0]);
	}
}

/**
 * @brief  串口发送完成回调：USART1 喂调试 TX 环，USART2 喂网页 TX 环
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)
    {
        if(txHead != txTail)
        {
            txTail = (txTail + 1) % TX_BUFFER_SIZE;
            HAL_UART_Transmit_IT(huart, &txBuffer[txTail], 1);
        }
    }
    else if(huart->Instance == USART2)
    {
        WebSerial_OnTxDone();
    }
}

/**
 * @brief  串口错误回调：清溢出标志并重新武装接收中断
 * @note   HAL 把 ORE(溢出) 视为"阻塞错误"：会 UART_EndRxTransfer() 中止接收并
 *         清除 RXNEIE，且不再自动重启。若不在此处重新 HAL_UART_Receive_IT，
 *         一次溢出就会导致该串口永久收不到数据（网页命令全部失效）。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        HAL_UART_Receive_IT(&huart1, &aRxBuffer[0], 1);
    }
    else if(huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        HAL_UART_Receive_IT(&huart2, &aRxBuffer2[0], 1);
    }
}

/* USER CODE END 1 */

