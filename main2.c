#include "stm32f10x.h"

/*=============================================================================
 * 野火 F103 指南者：按键控制七色 LED 与蜂鸣器（不使用任何定时器）
 *
 * 硬件：
 *   蜂鸣器 BEEP -> PA8，高电平响
 *   LED_R -> PB5、LED_G -> PB0、LED_B -> PB1，低电平点亮
 *   KEY1  -> PA0，按下高电平（外部 4.7K 下拉）
 *   KEY2  -> PC13，按下高电平（外部 4.7K 下拉）
 *
 * 操作：
 *   K1：每按一次切换一种灯色，顺序 红 -> 绿 -> 蓝 -> 红绿 -> 红蓝 -> 绿蓝 -> 红绿蓝 -> 灭 -> 红 ...
 *   K2：按一次蜂鸣器响，再按一次停
 *============================================================================*/

/* 蜂鸣器 */
#define BEEP_ON()               GPIO_SetBits(GPIOA, GPIO_Pin_8)
#define BEEP_OFF()              GPIO_ResetBits(GPIOA, GPIO_Pin_8)

/* 三色 LED：低电平点亮 */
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

/* 按键：按下为高电平 */
#define KEY1_READ()             GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0)
#define KEY2_READ()             GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_13)

#define KEY_DEBOUNCE_CNT        (0x5000UL)      /* 软件消抖循环次数 */

/*=============================================================================
 * 蜂鸣器 / LED 初始化
 *============================================================================*/
static void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    BEEP_OFF();
}

static void LED_RGB_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_SetBits(GPIOB, LED_PIN_MASK);      /* 先拉高，避免初始化瞬间全亮 */

    GPIO_InitStructure.GPIO_Pin = LED_PIN_MASK;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    LED_R_OFF();
    LED_G_OFF();
    LED_B_OFF();
}

static void KEY_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

    /* 外部已有 4.7K 下拉，这里用浮空输入；若外部电阻缺失可改为 GPIO_Mode_IPD */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
}

/*=============================================================================
 * 软件延时与按键检测（不占用任何定时器）
 *============================================================================*/
static void Delay_Soft(uint32_t count)
{
    while (count--) {
        __NOP();
    }
}

/** @brief 返回 1 表示按键完成一次"按下并松开" */
static uint8_t KEY1_Pressed(void)
{
    if (KEY1_READ() == Bit_SET) {
        Delay_Soft(KEY_DEBOUNCE_CNT);
        if (KEY1_READ() == Bit_SET) {
            while (KEY1_READ() == Bit_SET) {
                /* 等待松开 */
            }
            Delay_Soft(KEY_DEBOUNCE_CNT);
            return 1U;
        }
    }
    return 0U;
}

static uint8_t KEY2_Pressed(void)
{
    if (KEY2_READ() == Bit_SET) {
        Delay_Soft(KEY_DEBOUNCE_CNT);
        if (KEY2_READ() == Bit_SET) {
            while (KEY2_READ() == Bit_SET) {
                /* 等待松开 */
            }
            Delay_Soft(KEY_DEBOUNCE_CNT);
            return 1U;
        }
    }
    return 0U;
}

/*=============================================================================
 * 七色控制
 *============================================================================*/
typedef enum {
    LED_COLOR_RED = 0,          /* 红 */
    LED_COLOR_GREEN,            /* 绿 */
    LED_COLOR_BLUE,             /* 蓝 */
    LED_COLOR_RED_GREEN,        /* 红绿 = 黄 */
    LED_COLOR_RED_BLUE,         /* 红蓝 = 品红 */
    LED_COLOR_GREEN_BLUE,       /* 绿蓝 = 青 */
    LED_COLOR_RGB,              /* 红绿蓝 = 白 */
    LED_COLOR_OFF,              /* 灭 */
    LED_COLOR_COUNT
} LedColor_TypeDef;

#define COLOR_BIT_R             0x01U
#define COLOR_BIT_G             0x02U
#define COLOR_BIT_B             0x04U

static const uint8_t s_colorTable[LED_COLOR_COUNT] = {
    COLOR_BIT_R,                            /* 红 */
    COLOR_BIT_G,                            /* 绿 */
    COLOR_BIT_B,                            /* 蓝 */
    COLOR_BIT_R | COLOR_BIT_G,              /* 红绿 */
    COLOR_BIT_R | COLOR_BIT_B,              /* 红蓝 */
    COLOR_BIT_G | COLOR_BIT_B,              /* 绿蓝 */
    COLOR_BIT_R | COLOR_BIT_G | COLOR_BIT_B,/* 红绿蓝 */
    0x00U                                   /* 灭 */
};

static uint8_t s_colorIndex = 0U;
static uint8_t s_beepOn = 0U;

/** @brief 按掩码设置三色灯，bit0=红 bit1=绿 bit2=蓝，置 1 为点亮 */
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

/*=============================================================================
 * 主函数
 *============================================================================*/
int main(void)
{
    Delay_Soft(0x1000UL);

    BEEP_Init();
    LED_RGB_Init();
    KEY_Init();

    LED_RGB_Set(0x00U);     /* 上电全灭 */
    BEEP_OFF();

    while (1) {
        if (KEY1_Pressed()) {
            s_colorIndex = (uint8_t)((s_colorIndex + 1U) % LED_COLOR_COUNT);
            LED_RGB_Set(s_colorTable[s_colorIndex]);
        }

        if (KEY2_Pressed()) {
            s_beepOn = (uint8_t)(!s_beepOn);
            if (s_beepOn) {
                BEEP_ON();
            } else {
                BEEP_OFF();
            }
        }
    }
}
