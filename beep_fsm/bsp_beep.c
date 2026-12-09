#include "bsp_beep.h"

/**
  * @brief  初始化蜂鸣器 GPIO（PA8，通用推挽输出，50MHz）
  *         初始化完成后默认关闭蜂鸣器，避免上电误响
  */
void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    BEEP_OFF();
}

/** @brief 打开蜂鸣器（PA8 输出高电平） */
void BEEP_On(void)
{
    BEEP_ON();
}

/** @brief 关闭蜂鸣器（PA8 输出低电平） */
void BEEP_Off(void)
{
    BEEP_OFF();
}

/** @brief 翻转蜂鸣器当前状态 */
void BEEP_Toggle(void)
{
    if (BEEP_IsOn()) {
        BEEP_OFF();
    } else {
        BEEP_ON();
    }
}

/** @brief 返回蜂鸣器当前是否响：1-响，0-不响 */
uint8_t BEEP_IsOn(void)
{
    return (GPIO_ReadOutputDataBit(BEEP_GPIO_PORT, BEEP_GPIO_PIN) == Bit_SET) ? 1U : 0U;
}
