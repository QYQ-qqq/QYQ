#ifndef __BSP_FSM_H
#define __BSP_FSM_H

#include "stm32f10x.h"

/* 蜂鸣器交替节奏：响 500ms -> 停 500ms -> 循环 */
#define BEEP_ON_TIME_MS         500U
#define BEEP_OFF_TIME_MS        500U

typedef enum {
    BEEP_STATE_OFF = 0,         /* 状态：不响 */
    BEEP_STATE_ON               /* 状态：响 */
} BeepState_TypeDef;

void BEEP_FSM_Init(void);
void BEEP_FSM_Run(void);
void BEEP_FSM_SetInterval(uint32_t on_ms, uint32_t off_ms);
BeepState_TypeDef BEEP_FSM_GetState(void);

#endif /* __BSP_FSM_H */
