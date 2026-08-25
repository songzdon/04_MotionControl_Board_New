/**
  ******************************************************************************
  * @file    spi_flash.c
  * @brief   W25Q64 SPI Flash 驱动 (通过 SPI1, CS=PA6)
  *          用于参数掉电存储，替代片内Flash模拟EEPROM
  ******************************************************************************
  */
#include "spi_flash.h"
#include <stdio.h>

/**
  * @brief  初始化 SPI Flash：等待就绪并校验 ID
  * @retval None（读取ID打印，校验失败打印告警）
  */
void sFLASH_Init(void)
{
    /* 显式使能 SPI1（HAL_SPI_Init 只配置不使能，需手动 enable 才能传输） */
    __HAL_SPI_ENABLE(&hspi1);

    /* 诊断：检查 SPI1 是否已使能 */
    if ((hspi1.Instance->CR1 & SPI_CR1_SPE) == 0)
    {
        printf("SPI1 not enabled!\r\n");
    }

    uint32_t id = sFLASH_ReadID();
    printf("SPI Flash ID: 0x%06lX\r\n", (unsigned long)id);
    if (id == sFLASH_ID_W25Q64)
    {
        printf("W25Q64 detected OK\r\n");
    }
    else if (id == sFLASH_ID_W25Q128)
    {
        printf("W25Q128 detected OK\r\n");
    }
    else
    {
        printf("SPI Flash ID mismatch! Expected 0x%06lX or 0x%06lX\r\n",
               (unsigned long)sFLASH_ID_W25Q64, (unsigned long)sFLASH_ID_W25Q128);
    }
}

/**
  * @brief  读取 SPI Flash 的 JEDEC ID (0x9F)
  * @retval 24-bit 器件 ID (W25Q64 = 0xEF4017)
  */
uint32_t sFLASH_ReadID(void)
{
    uint32_t id = 0;
    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_RDID);
    id  = sFLASH_SendByte(sFLASH_DUMMY_BYTE) << 16;
    id |= sFLASH_SendByte(sFLASH_DUMMY_BYTE) << 8;
    id |= sFLASH_SendByte(sFLASH_DUMMY_BYTE);
    sFLASH_CS_HIGH();
    return id;
}

/**
  * @brief  擦除指定扇区 (4KB)
  * @param  SectorAddr: 扇区起始地址（4KB对齐）
  */
void sFLASH_EraseSector(uint32_t SectorAddr)
{
    sFLASH_WriteEnable();

    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_SE);
    sFLASH_SendByte((SectorAddr & 0xFF0000) >> 16);
    sFLASH_SendByte((SectorAddr & 0xFF00) >> 8);
    sFLASH_SendByte(SectorAddr & 0xFF);
    sFLASH_CS_HIGH();

    sFLASH_WaitForWriteEnd();
}

/**
  * @brief  整片擦除
  */
void sFLASH_EraseBulk(void)
{
    sFLASH_WriteEnable();

    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_BE);
    sFLASH_CS_HIGH();

    sFLASH_WaitForWriteEnd();
}

/**
  * @brief  页编程（单次最多 sFLASH_SPI_PAGESIZE 字节，且不能跨页）
  * @param  pBuffer: 待写数据指针
  * @param  WriteAddr: 目标地址
  * @param  NumByteToWrite: 写入字节数（≤ 256）
  */
void sFLASH_WritePage(uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    sFLASH_WriteEnable();

    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_WRITE);
    sFLASH_SendByte((WriteAddr & 0xFF0000) >> 16);
    sFLASH_SendByte((WriteAddr & 0xFF00) >> 8);
    sFLASH_SendByte(WriteAddr & 0xFF);

    while (NumByteToWrite--)
    {
        sFLASH_SendByte(*pBuffer);
        pBuffer++;
    }
    sFLASH_CS_HIGH();

    sFLASH_WaitForWriteEnd();
}

/**
  * @brief  写任意长度数据（自动处理跨页，最多跨 256 字节页边界）
  * @note   目标扇区必须已擦除（写只能 1→0）
  */
void sFLASH_WriteBuffer(uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    uint8_t NumOfPage = 0, NumOfSingle = 0, Addr = 0, count = 0, temp = 0;

    Addr = WriteAddr % sFLASH_SPI_PAGESIZE;
    count = sFLASH_SPI_PAGESIZE - Addr;
    NumOfPage =  NumByteToWrite / sFLASH_SPI_PAGESIZE;
    NumOfSingle = NumByteToWrite % sFLASH_SPI_PAGESIZE;

    if (Addr == 0) /* 页对齐 */
    {
        if (NumOfPage == 0)
        {
            sFLASH_WritePage(pBuffer, WriteAddr, NumByteToWrite);
        }
        else
        {
            while (NumOfPage--)
            {
                sFLASH_WritePage(pBuffer, WriteAddr, sFLASH_SPI_PAGESIZE);
                WriteAddr += sFLASH_SPI_PAGESIZE;
                pBuffer += sFLASH_SPI_PAGESIZE;
            }
            sFLASH_WritePage(pBuffer, WriteAddr, NumOfSingle);
        }
    }
    else /* 非页对齐 */
    {
        if (NumOfPage == 0)
        {
            if (NumOfSingle > count)
            {
                temp = NumOfSingle - count;
                sFLASH_WritePage(pBuffer, WriteAddr, count);
                WriteAddr += count;
                pBuffer += count;
                sFLASH_WritePage(pBuffer, WriteAddr, temp);
            }
            else
            {
                sFLASH_WritePage(pBuffer, WriteAddr, NumByteToWrite);
            }
        }
        else
        {
            NumByteToWrite -= count;
            NumOfPage = NumByteToWrite / sFLASH_SPI_PAGESIZE;
            NumOfSingle = NumByteToWrite % sFLASH_SPI_PAGESIZE;

            sFLASH_WritePage(pBuffer, WriteAddr, count);
            WriteAddr += count;
            pBuffer += count;

            while (NumOfPage--)
            {
                sFLASH_WritePage(pBuffer, WriteAddr, sFLASH_SPI_PAGESIZE);
                WriteAddr += sFLASH_SPI_PAGESIZE;
                pBuffer += sFLASH_SPI_PAGESIZE;
            }

            if (NumOfSingle != 0)
            {
                sFLASH_WritePage(pBuffer, WriteAddr, NumOfSingle);
            }
        }
    }
}

/**
  * @brief  读任意长度数据
  */
void sFLASH_ReadBuffer(uint8_t* pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead)
{
    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_READ);
    sFLASH_SendByte((ReadAddr & 0xFF0000) >> 16);
    sFLASH_SendByte((ReadAddr & 0xFF00) >> 8);
    sFLASH_SendByte(ReadAddr & 0xFF);

    while (NumByteToRead--)
    {
        *pBuffer = sFLASH_SendByte(sFLASH_DUMMY_BYTE);
        pBuffer++;
    }
    sFLASH_CS_HIGH();
}

/**
  * @brief  通过 SPI 发送/接收一个字节（带超时保护，防止SPI异常时卡死看门狗）
  */
uint8_t sFLASH_SendByte(uint8_t byte)
{
    uint32_t timeout = 0x1FFFFF;

    /* 等待 TXE（发送缓冲空） */
    while (__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_TXE) == RESET)
    {
        if (--timeout == 0U)
        {
            printf("SPI TX timeout!\r\n");
            return 0xFF;
        }
    }
    WRITE_REG(hspi1.Instance->DR, byte);

    /* 等待 RXNE（接收缓冲非空） */
    timeout = 0x1FFFFF;
    while (__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE) == RESET)
    {
        if (--timeout == 0U)
        {
            printf("SPI RX timeout!\r\n");
            return 0xFF;
        }
    }
    return READ_REG(hspi1.Instance->DR);
}

/**
  * @brief  写使能 (0x06)
  */
void sFLASH_WriteEnable(void)
{
    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_WREN);
    sFLASH_CS_HIGH();
}

/**
  * @brief  等待写入完成（轮询状态寄存器 WIP 位）
  */
void sFLASH_WaitForWriteEnd(void)
{
    uint8_t flashstatus = 0;

    sFLASH_CS_LOW();
    sFLASH_SendByte(sFLASH_CMD_RDSR);
    do
    {
        flashstatus = sFLASH_SendByte(sFLASH_DUMMY_BYTE);
    } while ((flashstatus & sFLASH_WIP_FLAG) != 0);
    sFLASH_CS_HIGH();
}
