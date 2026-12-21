#ifndef __BSP_ILI9341_LCD_H
#define __BSP_ILI9341_LCD_H

#include "stm32f10x.h"

/* ILI9341 分辨率（横屏 320x240） */
#define LCD_WIDTH           320U
#define LCD_HEIGHT          240U

/* 常用颜色（RGB565） */
#define CLR_BLACK       0x0000U
#define CLR_WHITE       0xFFFFU
#define CLR_RED         0xF800U
#define CLR_GREEN       0x07E0U
#define CLR_BLUE        0x001FU
#define CLR_YELLOW      0xFFE0U
#define CLR_CYAN        0x07FFU
#define CLR_MAGENTA     0xF81FU
#define CLR_GRAY        0x8410U
#define CLR_DARKBLUE    0x0010U

void ILI9341_Init(void);
void ILI9341_SetCursor(uint16_t x, uint16_t y);
void ILI9341_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
void ILI9341_WriteRAM_Prepare(void);
void ILI9341_FillRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void ILI9341_Clear(uint16_t color);
void ILI9341_DrawPixel(uint16_t x, uint16_t y, uint16_t color);
void ILI9341_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg, uint8_t scale);
void ILI9341_DrawString(uint16_t x, uint16_t y, const char *str, uint16_t color, uint16_t bg, uint8_t scale);

#endif
