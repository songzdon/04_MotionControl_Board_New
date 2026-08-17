#ifndef _sram_H
#define _sram_H

#include "main.h"


//使用NOR/SRAM 的 Bank1.sector3,地址位为HADDR[27,26]=10 
//对于IS61LV25616/IS62WV25616,地址线范围为A0~A17 
//对于IS61LV51216/IS62WV51216,地址线范围为A0~A18
#define Bank1_SRAM3_ADDR    ((uint32_t)(0x68000000))	

void FSMC_SRAM_WriteBuffer(uint8_t* pBuffer,uint32_t WriteAddr,uint32_t NumHalfwordToWrite);
void FSMC_SRAM_ReadBuffer(uint8_t* pBuffer,uint32_t ReadAddr,uint32_t NumHalfwordToRead);

#endif