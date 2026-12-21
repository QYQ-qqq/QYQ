#ifndef __BSP_XPT2046_H
#define __BSP_XPT2046_H

#include "stm32f10x.h"

/* XPT2046（软件SPI）：SCK=PE0 DIN=PE2 DOUT=PE3 CS=PD13 PENIRQ=PE4 */
void XPT2046_Init(void);
uint8_t XPT2046_IsPressed(void);
uint8_t XPT2046_ReadXY(uint16_t *x, uint16_t *y);

#endif
