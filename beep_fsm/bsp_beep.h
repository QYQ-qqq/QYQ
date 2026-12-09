#ifndef __BSP_BEEP_H
#define __BSP_BEEP_H

#include "stm32f10x.h"

/*
 * 野火 F103 指南者开发板原理图：BEEP 网络连接到 PA8
 * 三极管驱动电路：PA8 高电平 -> 蜂鸣器响；PA8 低电平 -> 蜂鸣器不响
 */
#define BEEP_GPIO_PORT          GPIOA
#define BEEP_GPIO_CLK           RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN           GPIO_Pin_8

#define BEEP_ON()               GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()              GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

void BEEP_Init(void);
void BEEP_On(void);
void BEEP_Off(void);
void BEEP_Toggle(void);
uint8_t BEEP_IsOn(void);

#endif /* __BSP_BEEP_H */
