#ifndef __BSP_DELAY_H
#define __BSP_DELAY_H

#include "stm32f10x.h"

/*
 * 基于 SysTick 的毫秒/微秒延时（标准库工程，无需操作系统）
 * 使用前先调用 Delay_Init()
 */
void Delay_Init(void);
void Delay_Ms(uint32_t ms);
void Delay_Us(uint32_t us);

#endif /* __BSP_DELAY_H */
