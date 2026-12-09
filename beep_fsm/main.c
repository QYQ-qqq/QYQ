#include "stm32f10x.h"
#include "misc.h"       /* SysTick_CLKSourceConfig 在此声明 */

/*=============================================================================
 * 一、蜂鸣器驱动（野火 F103 指南者：BEEP -> PA8，高电平响、低电平不响）
 *============================================================================*/
#define BEEP_GPIO_PORT          GPIOA
#define BEEP_GPIO_CLK           RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN           GPIO_Pin_8

#define BEEP_ON()               GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()              GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

/** @brief 初始化蜂鸣器 GPIO：PA8 推挽输出 50MHz，默认关闭防止上电误响 */
static void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    BEEP_OFF();
}

static void BEEP_On(void)
{
    BEEP_ON();
}

static void BEEP_Off(void)
{
    BEEP_OFF();
}

/*=============================================================================
 * 二、延时模块（SysTick，HCLK/8 作为时钟源）
 *============================================================================*/
static uint32_t s_fac_us = 0U;   /* 1us 对应的 SysTick 计数值 */

/** @brief 延时初始化：SystemInit() 已由启动文件调用，SystemCoreClock 为实际主频 */
static void Delay_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    s_fac_us = SystemCoreClock / 8000000UL;   /* 72MHz 时为 9 */
}

/** @brief 阻塞等待指定 SysTick 计数值 */
static void Delay_Ticks(uint32_t ticks)
{
    if (ticks == 0U) {
        return;
    }

    SysTick->LOAD = ticks - 1UL;
    SysTick->VAL = 0UL;                        /* 清当前值，同时清 COUNTFLAG */
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;

    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) {
        /* 等待计数到 0 */
    }

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->VAL = 0UL;
}

static void Delay_Ms(uint32_t ms)
{
    while (ms--) {
        Delay_Ticks(s_fac_us * 1000UL);
    }
}

/*=============================================================================
 * 三、蜂鸣器状态机：响 500ms -> 停 500ms -> 循环
 *============================================================================*/
#define BEEP_ON_TIME_MS         500U
#define BEEP_OFF_TIME_MS        500U

typedef enum {
    BEEP_STATE_OFF = 0,         /* 不响 */
    BEEP_STATE_ON               /* 响 */
} BeepState_TypeDef;

static BeepState_TypeDef s_beepState = BEEP_STATE_OFF;
static uint32_t s_onTimeMs = BEEP_ON_TIME_MS;
static uint32_t s_offTimeMs = BEEP_OFF_TIME_MS;

/** @brief 状态机初始化：进入“不响”状态 */
static void BEEP_FSM_Init(void)
{
    s_beepState = BEEP_STATE_OFF;
    BEEP_Off();
}

/**
  * @brief 状态机驱动函数，主循环中周期性调用
  *        OFF --(停 offTimeMs)--> ON --(响 onTimeMs)--> OFF
  */
static void BEEP_FSM_Run(void)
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

/*=============================================================================
 * 四、主函数
 *============================================================================*/
int main(void)
{
    Delay_Init();       /* SysTick 延时初始化 */
    BEEP_Init();        /* PA8 推挽输出，初始关闭 */
    BEEP_FSM_Init();    /* 状态机进入“不响”状态 */

    while (1) {
        BEEP_FSM_Run(); /* 500ms 响 / 500ms 停，循环交替 */
    }
}
