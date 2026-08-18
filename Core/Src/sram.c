#include "sram.h"
#include "fsmc.h"

// 要写入的字节数
void FSMC_SRAM_WriteBuffer(uint8_t* pBuffer,uint32_t WriteAddr,uint32_t n)
{
	for(;n!=0;n--)  
	{										    
		*(volatile uint8_t*)(Bank1_SRAM3_ADDR+WriteAddr)=*pBuffer++;	 		
		WriteAddr++;
	}   
}		

//从指定地址(WriteAddr+Bank1_SRAM3_ADDR)开始,写入n个字节.
//pBuffer:字节指针
//WriteAddr:要写入的地址
//n:要写入的字节数
void FSMC_SRAM_ReadBuffer(uint8_t* pBuffer,uint32_t ReadAddr,uint32_t n)
{
	for(;n!=0;n--)  
	{											    
		*pBuffer++=*(volatile uint8_t*)(Bank1_SRAM3_ADDR+ReadAddr);    
		ReadAddr++;
	}  
} 