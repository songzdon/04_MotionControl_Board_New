#ifndef _tftlcd_H
#define _tftlcd_H

#include "main.h"

#define TFTLCD_ILI9488

#define LCD_LED HAL_GPIO_WritePin(GPIOC,GPIO_PIN_7,GPIO_PIN_SET);

#define TFTLCD_DIR 1

// TFTLCD地址结构体
typedef struct
{
	volatile uint16_t LCD_CMD;
	volatile uint16_t LCD_DATA;
} TFTLCD_TypeDef;

// 使用NOR/SRAM的 Bank1.sector4(NE4), 地址位HADDR[27,26]=11, A0作为数据命令区分线(RS) 
// 注意设置时STM32内部会右移一位对齐! 命令地址A0=0, 数据地址A0=1			    
#define TFTLCD_BASE        ((uint32_t)(0x6C000000))
#define TFTLCD             ((volatile TFTLCD_TypeDef *) TFTLCD_BASE)
  
// TFTLCD重要参数集
typedef struct  
{										    
	uint16_t width;			// LCD 宽度
	uint16_t height;			// LCD 高度
	uint16_t id;				// LCD ID
	uint8_t  dir;            // LCD 方向
} _tftlcd_data;

// LCD参数
extern _tftlcd_data tftlcd_data;	// 管理LCD重要参数
// LCD的前端颜色和背景色	   
extern uint16_t  FRONT_COLOR;  // 前端颜色 默认红色    
extern uint16_t  BACK_COLOR;   // 背景颜色 默认为白色

// 常用颜色宏
#define WHITE         	 0xFFFF
#define BLACK         	 0x0000	  
#define BLUE         	 0x001F
#define BRED             0XF81F
#define GRED 			 0XFFE0
#define GBLUE			 0X07FF
#define RED           	 0xF800
#define MAGENTA       	 0xF81F
#define GREEN         	 0x07E0
#define CYAN          	 0x7FFF
#define YELLOW        	 0xFFE0
#define BROWN 			 0XBC40 // 棕色
#define BRRED 			 0XFC07 // 棕红色
#define GRAY  			 0X8430 // 灰色
#define DARKBLUE      	 0X01CF	// 深蓝色
#define LIGHTBLUE      	 0X7D7C	// 浅蓝色  
#define GRAYBLUE       	 0X5458 // 灰蓝色
#define LIGHTGREEN     	 0X841F // 浅绿色
#define LIGHTGRAY        0XEF5B // 浅灰色(PANNEL)
#define LGRAY 			 0XC618 // 浅灰色(PANNEL),窗体背景色
#define LGRAYBLUE        0XA651 // 浅灰蓝色(中间层颜色)

// ========== 核心底层驱动函数（必须保留） ==========
void LCD_WriteCmd(uint16_t cmd);
void LCD_WriteData(uint16_t data);
void LCD_WriteCmdData(uint16_t cmd, uint16_t data);
void LCD_WriteData_Color(uint16_t color);

void TFTLCD_Init(void);              // 初始化
void LCD_Set_Window(uint16_t sx, uint16_t sy, uint16_t width, uint16_t height); // 设置窗口
void LCD_Display_Dir(uint8_t dir);        // 设置屏幕显示方向
void LCD_Clear(uint16_t Color);           // 清屏（初始化时调用，也可用于测试）

// ========== 字符串显示测试函数（保留） ==========
void LCD_ShowChar(uint16_t x, uint16_t y, uint8_t num, uint8_t size, uint8_t mode);   // 显示一个字符
void LCD_ShowString(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t size, uint8_t *p); // 显示字符串
void LCD_DrawFRONT_COLOR(uint16_t x, uint16_t y, uint16_t color);           // 画点（供字符显示使用）
uint32_t LCD_Pow(uint8_t m,uint8_t n);
void LCD_ShowxNum(uint16_t x,uint16_t y,uint32_t num,uint8_t len,uint8_t size,uint8_t mode);

void LCD_Color_Fill(uint16_t sx,uint16_t sy,uint16_t ex,uint16_t ey,uint16_t *color);
#endif