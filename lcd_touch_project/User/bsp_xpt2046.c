/*=============================================================================
 * XPT2046 电阻触摸驱动（软件模拟 SPI）
 *   SCK=PE0  DIN(MOSI)=PE2  DOUT(MISO)=PE3  CS=PD13  PENIRQ=PE4
 *   原理图 section4：DCLK=PE0, DIN=PE2, DOUT=PE3, CS#=PD13, PENIRQ=PE4
 *============================================================================*/
#include "bsp_xpt2046.h"
#include "bsp_ili9341_lcd.h"

/* 引脚宏 */
#define TP_SCK_PORT   GPIOE
#define TP_SCK_PIN    GPIO_Pin_0
#define TP_DIN_PORT   GPIOE
#define TP_DIN_PIN    GPIO_Pin_2
#define TP_DOUT_PORT  GPIOE
#define TP_DOUT_PIN   GPIO_Pin_3
#define TP_CS_PORT    GPIOD
#define TP_CS_PIN     GPIO_Pin_13
#define TP_PEN_PORT   GPIOE
#define TP_PEN_PIN    GPIO_Pin_4

#define TP_SCK_H()    GPIO_SetBits(TP_SCK_PORT, TP_SCK_PIN)
#define TP_SCK_L()    GPIO_ResetBits(TP_SCK_PORT, TP_SCK_PIN)
#define TP_DIN_H()    GPIO_SetBits(TP_DIN_PORT, TP_DIN_PIN)
#define TP_DIN_L()    GPIO_ResetBits(TP_DIN_PORT, TP_DIN_PIN)
#define TP_DOUT()     GPIO_ReadInputDataBit(TP_DOUT_PORT, TP_DOUT_PIN)
#define TP_CS_H()     GPIO_SetBits(TP_CS_PORT, TP_CS_PIN)
#define TP_CS_L()     GPIO_ResetBits(TP_CS_PORT, TP_CS_PIN)
#define TP_PEN()      GPIO_ReadInputDataBit(TP_PEN_PORT, TP_PEN_PIN)

/* 触摸原始值范围（按野火 3.2 寸电阻屏经验值，若点不准可微调） */
#define TP_X_RAW_MIN   380U
#define TP_X_RAW_MAX   3900U
#define TP_Y_RAW_MIN   380U
#define TP_Y_RAW_MAX   3900U

static void TP_Delay(void)
{
    volatile uint8_t i;
    for (i = 0U; i < 5U; i++) {
        __NOP();
    }
}

/** @brief 软件 SPI 读写一个字节（发命令，同时收应答） */
static uint8_t TP_SPI_RW(uint8_t data)
{
    uint8_t i;
    uint8_t recv = 0U;
    for (i = 0U; i < 8U; i++) {
        TP_SCK_L();
        if (data & 0x80U) {
            TP_DIN_H();
        } else {
            TP_DIN_L();
        }
        data <<= 1;
        TP_Delay();
        TP_SCK_H();
        if (TP_DOUT() == Bit_SET) {
            recv |= (uint8_t)(1U << (7U - i));
        }
        TP_Delay();
    }
    TP_SCK_L();
    return recv;
}

/** @brief 读 XPT2046 某通道 12 位值：cmd=0xD0 读X，0x90 读Y */
static uint16_t TP_ReadChannel(uint8_t cmd)
{
    uint16_t value;
    TP_CS_L();
    (void)TP_SPI_RW(cmd);              /* 发命令，丢弃返回 */
    value = ((uint16_t)TP_SPI_RW(0x00U) << 8);
    value |= TP_SPI_RW(0x00U);
    TP_CS_H();
    return (uint16_t)(value >> 3);     /* 12 位有效（去掉低3位噪声） */
}

void XPT2046_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE | RCC_APB2Periph_GPIOD |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* SCK / DIN / CS 推挽输出 */
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Pin = TP_SCK_PIN | TP_DIN_PIN;
    GPIO_Init(TP_SCK_PORT, &g);
    g.GPIO_Pin = TP_CS_PIN;
    GPIO_Init(TP_CS_PORT, &g);
    TP_SCK_L();
    TP_CS_H();

    /* DOUT 浮空输入 */
    g.GPIO_Pin = TP_DOUT_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(TP_DOUT_PORT, &g);

    /* PENIRQ 上拉输入（未按下为高，按下为低） */
    g.GPIO_Pin = TP_PEN_PIN;
    g.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(TP_PEN_PORT, &g);
}

uint8_t XPT2046_IsPressed(void)
{
    return (TP_PEN() == Bit_RESET) ? 1U : 0U;
}

/** @brief 读取当前触点，转换为 LCD 像素坐标；三次中值滤波 */
uint8_t XPT2046_ReadXY(uint16_t *x, uint16_t *y)
{
    uint16_t rx[3], ry[3], i, j, t;
    uint32_t lx, ly;

    if (!XPT2046_IsPressed()) {
        return 0U;
    }

    for (i = 0U; i < 3U; i++) {
        rx[i] = TP_ReadChannel(0xD0U);   /* 原始 X */
        ry[i] = TP_ReadChannel(0x90U);   /* 原始 Y */
    }
    /* 冒泡排序取中值 */
    for (i = 0U; i < 3U; i++) {
        for (j = i + 1U; j < 3U; j++) {
            if (rx[i] > rx[j]) { t = rx[i]; rx[i] = rx[j]; rx[j] = t; }
            if (ry[i] > ry[j]) { t = ry[i]; ry[i] = ry[j]; ry[j] = t; }
        }
    }

    /* 原始值 -> LCD 像素（野火横屏：X、Y 互换并反向） */
    lx = 4095U - (uint32_t)ry[1];
    ly = (uint32_t)rx[1];
    if (lx < TP_Y_RAW_MIN) lx = TP_Y_RAW_MIN;
    if (lx > TP_Y_RAW_MAX) lx = TP_Y_RAW_MAX;
    if (ly < TP_X_RAW_MIN) ly = TP_X_RAW_MIN;
    if (ly > TP_X_RAW_MAX) ly = TP_X_RAW_MAX;

    *x = (uint16_t)((lx - TP_Y_RAW_MIN) * (LCD_WIDTH - 1U) /
                    (TP_Y_RAW_MAX - TP_Y_RAW_MIN));
    *y = (uint16_t)((ly - TP_X_RAW_MIN) * (LCD_HEIGHT - 1U) /
                    (TP_X_RAW_MAX - TP_X_RAW_MIN));
    return 1U;
}
