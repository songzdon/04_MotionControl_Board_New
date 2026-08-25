#ifndef __SPI_FLASH_H
#define __SPI_FLASH_H

#include "main.h"
#include "spi.h"

/* ==================== W25Q64 指令集 ==================== */
#define sFLASH_CMD_WRITE          0x02  /* 页编程 */
#define sFLASH_CMD_WRSR           0x01  /* 写状态寄存器 */
#define sFLASH_CMD_WREN           0x06  /* 写使能 */
#define sFLASH_CMD_READ           0x03  /* 读数据 */
#define sFLASH_CMD_RDSR           0x05  /* 读状态寄存器 */
#define sFLASH_CMD_RDID           0x9F  /* 读ID */
#define sFLASH_CMD_SE             0x20  /* 扇区擦除 (4KB) */
#define sFLASH_CMD_BE             0xC7  /* 整片擦除 */
#define sFLASH_WIP_FLAG           0x01  /* 忙标志 (Write In Progress) */
#define sFLASH_DUMMY_BYTE         0xA5

/* ==================== W25Q 参数 ==================== */
#define sFLASH_SPI_PAGESIZE       256   /* 页大小 */
#define sFLASH_SECTOR_SIZE        4096  /* 扇区大小 */
#define sFLASH_ID_W25Q64          0xEF4017  /* W25Q64  (8MB) */
#define sFLASH_ID_W25Q128         0xEF4018  /* W25Q128 (16MB) */
/* 支持的器件ID集合（参数存储对容量不敏感，两者均可） */
#define sFLASH_ID                 sFLASH_ID_W25Q64   /* 默认期望 */

/* ==================== 片选控制 (PA6) ==================== */
#define sFLASH_CS_LOW()       HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET)
#define sFLASH_CS_HIGH()      HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET)

/* ==================== 函数原型 ==================== */
void     sFLASH_Init(void);
uint32_t sFLASH_ReadID(void);
void     sFLASH_EraseSector(uint32_t SectorAddr);
void     sFLASH_EraseBulk(void);
void     sFLASH_WritePage(uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
void     sFLASH_WriteBuffer(uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite);
void     sFLASH_ReadBuffer(uint8_t* pBuffer, uint32_t ReadAddr, uint16_t NumByteToRead);
uint8_t  sFLASH_SendByte(uint8_t byte);
void     sFLASH_WriteEnable(void);
void     sFLASH_WaitForWriteEnd(void);

#endif //__SPI_FLASH_H
