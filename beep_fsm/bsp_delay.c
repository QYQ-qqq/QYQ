#include "bsp_delay.h"
#include "misc.h"

/* SysTick 时钟选 HCLK/8，系统 72MHz 时为 9MHz，即 1us = 9 个时钟 */
static uint32_t s_fac_us = 0U;

/**
  * @brief  延时初始化：配置 SysTick 时钟源，并计算 1us 对应的计数值
  *         注意：SystemInit() 在启动文件中已调用，SystemCoreClock 为实际系统频率
  */
void Delay_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    s_fac_us = SystemCoreClock / 8000000UL;
}

/**
  * @brief  阻塞延时指定 SysTick 计数值
  */
static void Delay_Ticks(uint32_t ticks)
{
    if (ticks == 0U) {
        return;
    }

    SysTick->LOAD = ticks - 1UL;             /* 装载计数值 */
    SysTick->VAL = 0UL;                      /* 清当前值，同时清 COUNTFLAG */
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;

    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) {
        /* 等待计数到 0 */
    }

    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    SysTick->VAL = 0UL;
}

/** @brief 微秒级延时 */
void Delay_Us(uint32_t us)
{
    while (us--) {
        Delay_Ticks(s_fac_us);
    }
}

/** @brief 毫秒级延时 */
void Delay_Ms(uint32_t ms)
{
    while (ms--) {
        Delay_Ticks(s_fac_us * 1000UL);
    }
}
