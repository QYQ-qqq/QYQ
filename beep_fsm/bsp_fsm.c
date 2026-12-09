#include "bsp_fsm.h"
#include "bsp_beep.h"
#include "bsp_delay.h"

static BeepState_TypeDef s_beepState = BEEP_STATE_OFF;
static uint32_t s_onTimeMs = BEEP_ON_TIME_MS;
static uint32_t s_offTimeMs = BEEP_OFF_TIME_MS;

/**
  * @brief  蜂鸣器状态机初始化：进入“不响”状态并关闭蜂鸣器
  */
void BEEP_FSM_Init(void)
{
    s_beepState = BEEP_STATE_OFF;
    BEEP_Off();
}

/**
  * @brief  蜂鸣器状态机驱动函数，主循环中周期性调用
  *
  *        状态转移：
  *          OFF --(延时 offTimeMs)--> ON
  *          ON  --(延时 onTimeMs)--> OFF
  *
  *        每个状态进入时先设置输出，再延时保持，然后切换到下一状态。
  */
void BEEP_FSM_Run(void)
{
    switch (s_beepState) {

        case BEEP_STATE_OFF:
            BEEP_Off();
            Delay_Ms(s_offTimeMs);
            s_beepState = BEEP_STATE_ON;
            break;

        case BEEP_STATE_ON:
            BEEP_On();
            Delay_Ms(s_onTimeMs);
            s_beepState = BEEP_STATE_OFF;
            break;

        default:
            BEEP_FSM_Init();                /* 状态异常时回到初始状态 */
            break;
    }
}

/**
  * @brief  修改响/停时长，单位 ms
  */
void BEEP_FSM_SetInterval(uint32_t on_ms, uint32_t off_ms)
{
    s_onTimeMs = on_ms;
    s_offTimeMs = off_ms;
}

/**
  * @brief  获取当前状态
  */
BeepState_TypeDef BEEP_FSM_GetState(void)
{
    return s_beepState;
}
