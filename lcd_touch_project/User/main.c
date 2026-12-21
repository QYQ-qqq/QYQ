/*=============================================================================
 * 野火 F103 指南者：ILI9341 触摸屏 + DHT11 温湿度 双页面英文 UI
 *
 * 硬件（原理图确认）：
 *   ILI9341(FSMC NE1) : RS=PD11 CS=PD7 RD=PD4 WR=PD5 RST=PE1 BL=PD12
 *                       D0-D15 = PD14/PD15/PD0/PD1/PE7-PE15/PD8-PD10
 *   XPT2046(软件SPI)  : SCK=PE0 DIN=PE2 DOUT=PE3 CS=PD13 PENIRQ=PE4
 *   DHT11             : DATA=PE6, 板子 3.3V 供电
 *   蜂鸣器 BEEP       : PA8 高电平响
 *   LED_R             : PB5 低电平亮
 *
 * 功能：
 *   Page1(主页)：实时温度/湿度 + 状态 + 按钮 [MEASURE] [NEXT>]
 *   Page2(信息)：姓名 QIYUQIU / 学号 249051191049 + [SENSOR] [<BACK]
 *   触摸按钮可翻页/触发动作
 *============================================================================*/
#include "stm32f10x.h"
#include "misc.h"
#include "bsp_ili9341_lcd.h"
#include "bsp_xpt2046.h"

/* ---- 显示信息（按需修改） ---- */
#define STUDENT_NAME     "QIYUQIU"
#define STUDENT_ID       "249051191049"
#define DHT11_US_LOOP    (8U)
#define DHT_REPORT_MS    2000U

/* ---- DHT11 PE6 ---- */
#define DHT_PORT    GPIOE
#define DHT_PIN     GPIO_Pin_6
#define DHT_OUT_0() GPIO_ResetBits(DHT_PORT, DHT_PIN)
#define DHT_OUT_1() GPIO_SetBits(DHT_PORT, DHT_PIN)
#define DHT_IN()    GPIO_ReadInputDataBit(DHT_PORT, DHT_PIN)

/* ---- BEEP / LED ---- */
#define BEEP_ON()   GPIO_SetBits(GPIOA, GPIO_Pin_8)
#define BEEP_OFF()  GPIO_ResetBits(GPIOA, GPIO_Pin_8)
#define LED_R_ON()  GPIO_ResetBits(GPIOB, GPIO_Pin_5)
#define LED_R_OFF() GPIO_SetBits(GPIOB, GPIO_Pin_5)

static volatile uint32_t s_msTicks;
static uint8_t  s_page = 0U;                 /* 0=主页 1=信息页 */
static uint8_t  s_temp = 0U, s_humi = 0U;    /* DHT11 温湿度整数 */
static uint8_t  s_dhtOk = 0U;                /* 最近一次读取是否成功 */
static uint8_t  s_measureOn = 0U;            /* MEASURE 按钮状态 */
static uint32_t s_lastDhtMs = 0U;

/*=============================================================================
 * 时基
 *============================================================================*/
static void SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000U);
}

void SysTick_Handler(void)
{
    s_msTicks++;
}

static void Delay_Ms(uint32_t ms)
{
    uint32_t start = s_msTicks;
    while ((s_msTicks - start) < ms) {
    }
}

static void Delay_Us(uint32_t us)
{
    volatile uint32_t i;
    while (us--) {
        i = DHT11_US_LOOP;
        while (i--) {
            __NOP();
        }
    }
}

/*=============================================================================
 * DHT11
 *============================================================================*/
static void DHT_Mode_Out(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = DHT_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT_PORT, &g);
}

static void DHT_Mode_In(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = DHT_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT_PORT, &g);
}

static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    DHT_Mode_Out();
    DHT_OUT_1();
}

static uint8_t DHT_WaitLevel(uint8_t level, uint16_t us)
{
    while (DHT_IN() != level) {
        if (us-- == 0U) return 1U;
        Delay_Us(1U);
    }
    return 0U;
}

static uint8_t DHT_ReadByte(void)
{
    uint8_t i, byte = 0U;
    for (i = 0U; i < 8U; i++) {
        if (DHT_WaitLevel(Bit_SET, 100U) != 0U) break;
        Delay_Us(40U);
        byte <<= 1;
        if (DHT_IN() == Bit_SET) byte |= 0x01U;
        if (DHT_WaitLevel(Bit_RESET, 100U) != 0U) break;
    }
    return byte;
}

static uint8_t DHT11_Read(uint8_t *buf)
{
    uint8_t i;
    DHT_Mode_Out();
    DHT_OUT_0();
    Delay_Ms(20U);
    DHT_OUT_1();
    Delay_Us(30U);
    DHT_Mode_In();

    if (DHT_WaitLevel(Bit_RESET, 100U) != 0U) return 1U;
    if (DHT_WaitLevel(Bit_SET, 100U) != 0U) return 1U;

    for (i = 0U; i < 5U; i++) {
        buf[i] = DHT_ReadByte();
    }
    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4]) return 1U;
    return 0U;
}

/*=============================================================================
 * 基础外设
 *============================================================================*/
static void BEEP_LED_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Pin = GPIO_Pin_8;
    GPIO_Init(GPIOA, &g);
    BEEP_OFF();

    g.GPIO_Pin = GPIO_Pin_5;
    GPIO_Init(GPIOB, &g);
    LED_R_OFF();
}

/*=============================================================================
 * UI 绘制
 *============================================================================*/
typedef struct {
    uint16_t x0, y0, x1, y1;
} Button;

static const Button s_page0Btns[2] = {
    { 22U, 172U, 150U, 218U },   /* MEASURE */
    { 170U, 172U, 298U, 218U },  /* NEXT > */
};
static const Button s_page1Btns[2] = {
    { 22U, 172U, 150U, 218U },   /* SENSOR */
    { 170U, 172U, 298U, 218U },  /* < BACK */
};

static void DrawButton(const Button *b, const char *label, uint16_t fill)
{
    uint16_t len = 0U;
    const char *p = label;

    ILI9341_FillRect(b->x0, b->y0, b->x1, b->y1, fill);
    ILI9341_FillRect(b->x0, b->y0, b->x1, b->y0 + 2U, CLR_WHITE);
    ILI9341_FillRect(b->x0, b->y1 - 2U, b->x1, b->y1, CLR_WHITE);
    ILI9341_FillRect(b->x0, b->y0, b->x0 + 2U, b->y1, CLR_WHITE);
    ILI9341_FillRect(b->x1 - 2U, b->y0, b->x1, b->y1, CLR_WHITE);

    while (*p++) len++;
    ILI9341_DrawString((uint16_t)(b->x0 + (b->x1 - b->x0 + 1U - len * 9U) / 2U),
                       (uint16_t)(b->y0 + 20U), label, CLR_WHITE, fill, 1U);
}

static void DrawHeader(const char *title)
{
    ILI9341_FillRect(0U, 0U, LCD_WIDTH - 1U, 44U, CLR_DARKBLUE);
    ILI9341_DrawString(16U, 14U, title, CLR_WHITE, CLR_DARKBLUE, 2U);
}

/* 画温湿度数值（主页两卡片共用） */
static void DrawSensorValues(void)
{
    uint8_t tb[4];

    tb[0] = (uint8_t)('0' + (s_temp / 10U) % 10U);
    tb[1] = (uint8_t)('0' + (s_temp % 10U));
    tb[2] = 'C'; tb[3] = 0U;
    ILI9341_DrawString(30U, 112U, (const char *)tb, CLR_YELLOW, CLR_GRAY, 2U);

    tb[0] = (uint8_t)('0' + (s_humi / 10U) % 10U);
    tb[1] = (uint8_t)('0' + (s_humi % 10U));
    tb[2] = '%'; tb[3] = 0U;
    ILI9341_DrawString(184U, 112U, (const char *)tb, CLR_CYAN, CLR_GRAY, 2U);
}

static void DrawStatus(void)
{
    ILI9341_DrawString(16U, 54U, "STATUS:", CLR_CYAN, CLR_BLACK, 1U);
    ILI9341_DrawString(88U, 54U, s_dhtOk ? "DHT11 OK" : "NO SENSOR",
                       s_dhtOk ? CLR_GREEN : CLR_RED, CLR_BLACK, 1U);
}

/** @brief 主页 */
static void DrawPage0(void)
{
    ILI9341_Clear(CLR_BLACK);
    DrawHeader("ENV MONITOR");
    DrawStatus();

    /* 温度卡片 */
    ILI9341_FillRect(16U, 78U, 150U, 158U, CLR_GRAY);
    ILI9341_FillRect(16U, 78U, 150U, 82U, CLR_RED);
    ILI9341_DrawString(30U, 90U, "TEMP", CLR_WHITE, CLR_GRAY, 1U);

    /* 湿度卡片 */
    ILI9341_FillRect(170U, 78U, 304U, 158U, CLR_GRAY);
    ILI9341_FillRect(170U, 78U, 304U, 82U, CLR_CYAN);
    ILI9341_DrawString(184U, 90U, "HUMI", CLR_WHITE, CLR_GRAY, 1U);

    DrawSensorValues();

    ILI9341_DrawString(16U, 162U, "Touch a button below", CLR_GRAY, CLR_BLACK, 1U);

    DrawButton(&s_page0Btns[0], s_measureOn ? "BEEP ON" : "MEASURE",
               s_measureOn ? CLR_GREEN : CLR_DARKBLUE);
    DrawButton(&s_page0Btns[1], "NEXT >", CLR_DARKBLUE);
}

/** @brief 信息页 */
static void DrawPage1(void)
{
    ILI9341_Clear(CLR_BLACK);
    DrawHeader("USER INFO");

    ILI9341_DrawString(20U, 62U, "NAME :", CLR_CYAN, CLR_BLACK, 1U);
    ILI9341_DrawString(92U, 62U, STUDENT_NAME, CLR_WHITE, CLR_BLACK, 1U);

    ILI9341_DrawString(20U, 86U, "ID   :", CLR_CYAN, CLR_BLACK, 1U);
    ILI9341_DrawString(92U, 86U, STUDENT_ID, CLR_WHITE, CLR_BLACK, 1U);

    ILI9341_DrawString(20U, 118U, "BOARD : FIRE GUIDER", CLR_GRAY, CLR_BLACK, 1U);
    ILI9341_DrawString(20U, 138U, "LCD   : ILI9341 320x240", CLR_GRAY, CLR_BLACK, 1U);
    ILI9341_DrawString(20U, 158U, "TOUCH : XPT2046", CLR_GRAY, CLR_BLACK, 1U);

    DrawButton(&s_page1Btns[0], "SENSOR", CLR_DARKBLUE);
    DrawButton(&s_page1Btns[1], "< BACK", CLR_DARKBLUE);
}

/*=============================================================================
 * 触摸处理
 *============================================================================*/
static uint8_t InButton(uint16_t x, uint16_t y, const Button *b)
{
    return (x >= b->x0 && x <= b->x1 && y >= b->y0 && y <= b->y1) ? 1U : 0U;
}

static void HandleTouch(void)
{
    uint16_t x, y;
    uint8_t act = 0U;
    uint32_t i = 0U;

    if (!XPT2046_ReadXY(&x, &y)) return;

    if (s_page == 0U) {
        if (InButton(x, y, &s_page0Btns[0])) act = 1U;
        else if (InButton(x, y, &s_page0Btns[1])) act = 2U;
    } else {
        if (InButton(x, y, &s_page1Btns[0])) act = 3U;
        else if (InButton(x, y, &s_page1Btns[1])) act = 4U;
    }

    switch (act) {
        case 1U:                       /* MEASURE：蜂鸣器+红灯 开/关 */
            s_measureOn = (uint8_t)(!s_measureOn);
            if (s_measureOn) { BEEP_ON(); LED_R_ON(); }
            else { BEEP_OFF(); LED_R_OFF(); }
            DrawPage0();
            break;
        case 2U:                       /* NEXT > */
            s_page = 1U;
            DrawPage1();
            break;
        case 3U:                       /* SENSOR：回主页 */
        case 4U:                       /* < BACK */
            s_page = 0U;
            DrawPage0();
            break;
        default:
            break;
    }

    /* 等待松开，避免一次按压触发多次 */
    while (XPT2046_IsPressed() && i++ < 200000U) {
        Delay_Ms(1U);
    }
}

/*=============================================================================
 * main
 *============================================================================*/
int main(void)
{
    uint8_t buf[5];

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Init();

    BEEP_LED_Init();
    DHT11_Init();
    ILI9341_Init();
    XPT2046_Init();

    Delay_Ms(1000U);                   /* 等待 DHT11 上电稳定 */

    s_dhtOk = (DHT11_Read(buf) == 0U) ? 1U : 0U;
    if (s_dhtOk) {
        s_humi = buf[0];
        s_temp = buf[2];
    }
    s_lastDhtMs = s_msTicks;

    DrawPage0();

    while (1) {
        HandleTouch();

        if ((uint32_t)(s_msTicks - s_lastDhtMs) >= DHT_REPORT_MS) {
            s_lastDhtMs = s_msTicks;
            if (DHT11_Read(buf) == 0U) {
                s_dhtOk = 1U;
                s_humi = buf[0];
                s_temp = buf[2];
            } else {
                s_dhtOk = 0U;
            }
            if (s_page == 0U) {
                DrawStatus();
                DrawSensorValues();
            }
        }
    }
}
