#include "stm32f10x.h"
#include "misc.h"       /* SysTick_CLKSourceConfig 在此声明 */

/*=============================================================================
 * 一、硬件连接（野火 F103 指南者）
 *   蜂鸣器 BEEP -> PA8，高电平响
 *   三色灯 LED_R -> PB5、LED_G -> PB0、LED_B -> PB1，低电平点亮（共阳）
 *============================================================================*/

/* 蜂鸣器 */
#define BEEP_GPIO_CLK           RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN           GPIO_Pin_8
#define BEEP_ON()               GPIO_SetBits(GPIOA, BEEP_GPIO_PIN)
#define BEEP_OFF()              GPIO_ResetBits(GPIOA, BEEP_GPIO_PIN)

/* 三色 LED：低电平点亮，高电平熄灭 */
#define LED_R_PIN               GPIO_Pin_5
#define LED_G_PIN               GPIO_Pin_0
#define LED_B_PIN               GPIO_Pin_1
#define LED_PIN_MASK            (LED_R_PIN | LED_G_PIN | LED_B_PIN)

#define LED_R_ON()              GPIO_ResetBits(GPIOB, LED_R_PIN)
#define LED_R_OFF()             GPIO_SetBits(GPIOB, LED_R_PIN)
#define LED_G_ON()              GPIO_ResetBits(GPIOB, LED_G_PIN)
#define LED_G_OFF()             GPIO_SetBits(GPIOB, LED_G_PIN)
#define LED_B_ON()              GPIO_ResetBits(GPIOB, LED_B_PIN)
#define LED_B_OFF()             GPIO_SetBits(GPIOB, LED_B_PIN)

/** @brief 蜂鸣器初始化，默认关闭 */
static void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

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

/** @brief 三色灯初始化，默认全灭 */
static void LED_RGB_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* 先置高再初始化，避免初始化瞬间三个灯全亮 */
    GPIO_SetBits(GPIOB, LED_PIN_MASK);

    GPIO_InitStructure.GPIO_Pin = LED_PIN_MASK;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    LED_R_OFF();
    LED_G_OFF();
    LED_B_OFF();
}

/*=============================================================================
 * 二、延时模块（SysTick，HCLK/8 作为时钟源）
 *============================================================================*/
static uint32_t s_fac_us = 0U;   /* 1us 对应的 SysTick 计数值 */

/** @brief SystemInit() 已由启动文件调用，SystemCoreClock 为实际主频 */
static void Delay_Init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    s_fac_us = SystemCoreClock / 8000000UL;   /* 72MHz 时为 9 */
}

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
 * 三、七色循环状态机
 *   红 -> 蓝 -> 绿 -> 品红(红+蓝) -> 青(蓝+绿) -> 黄(绿+红) -> 白(红+绿+蓝)
 *   每种颜色保持 COLOR_HOLD_MS，切换时蜂鸣器响 BEEP_BEEP_MS 作为提示
 *============================================================================*/
#define COLOR_HOLD_MS           500U
#define BEEP_BEEP_MS            100U

#define COLOR_BIT_R             0x01U
#define COLOR_BIT_G             0x02U
#define COLOR_BIT_B             0x04U

static const uint8_t s_colorTable[] = {
    COLOR_BIT_R,                                /* 红 */
    COLOR_BIT_B,                                /* 蓝 */
    COLOR_BIT_G,                                /* 绿 */
    COLOR_BIT_R | COLOR_BIT_B,                  /* 品红：红 + 蓝 */
    COLOR_BIT_B | COLOR_BIT_G,                  /* 青：蓝 + 绿 */
    COLOR_BIT_G | COLOR_BIT_R,                  /* 黄：绿 + 红 */
    COLOR_BIT_R | COLOR_BIT_G | COLOR_BIT_B     /* 白：红 + 绿 + 蓝 */
};
#define COLOR_COUNT             (sizeof(s_colorTable) / sizeof(s_colorTable[0]))

static uint8_t s_colorIndex = 0U;

/** @brief 按颜色掩码设置三色灯，bit0=红 bit1=绿 bit2=蓝，置 1 表示点亮 */
static void LED_RGB_Set(uint8_t mask)
{
    if (mask & COLOR_BIT_R) {
        LED_R_ON();
    } else {
        LED_R_OFF();
    }

    if (mask & COLOR_BIT_G) {
        LED_G_ON();
    } else {
        LED_G_OFF();
    }

    if (mask & COLOR_BIT_B) {
        LED_B_ON();
    } else {
        LED_B_OFF();
    }
}

static void Color_FSM_Init(void)
{
    s_colorIndex = 0U;
    LED_RGB_Set(0U);        /* 全灭 */
    BEEP_Off();
}

/** @brief 每调用一次，输出一种颜色并前进到下一色 */
static void Color_FSM_Run(void)
{
    LED_RGB_Set(s_colorTable[s_colorIndex]);

    BEEP_On();
    Delay_Ms(BEEP_BEEP_MS);
    BEEP_Off();
    Delay_Ms(COLOR_HOLD_MS - BEEP_BEEP_MS);

    s_colorIndex = (uint8_t)((s_colorIndex + 1U) % COLOR_COUNT);
}

/*=============================================================================
 * 四、主函数
 *============================================================================*/
int main(void)
{
    Delay_Init();       /* SysTick 延时初始化 */
    BEEP_Init();        /* PA8 推挽输出，初始关闭 */
    LED_RGB_Init();     /* PB5/PB0/PB1 推挽输出，初始全灭 */
    Color_FSM_Init();   /* 状态机从第 1 种颜色开始 */

    while (1) {
        Color_FSM_Run();
    }
}
