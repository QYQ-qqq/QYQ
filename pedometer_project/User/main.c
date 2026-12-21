/*=============================================================================
 * 野火 F103 指南者：DHT11 温湿度 + MPU6050 晃动计步 + ILI9341 LCD 显示
 *
 * 硬件（原理图确认 / 用户指定）：
 *   DHT11   : DATA=PE6，板子 3.3V 供电
 *   MPU6050 : 模拟 IIC，SCL=PB6 / SDA=PB7（不使用硬件 IIC）
 *   ILI9341 : FSMC NE1，RS=PD11 CS=PD7 RD=PD4 WR=PD5 RST=PE1 BL=PD12
 *             D0-D15 = PD14/PD15/PD0/PD1/PE7-PE15/PD8-PD10
 *
 * 功能：
 *   1. 每 2s 读 DHT11 温湿度，显示在 LCD
 *   2. 每 15ms 读 MPU6050 三轴加速度，晃动检测计步（不强制步态识别）
 *   3. 温湿度 + 步数实时在 LCD 界面展示；K1(PA0) 按键可清零步数
 *============================================================================*/
#include "stm32f10x.h"
#include "misc.h"
#include "bsp_ili9341_lcd.h"
#include "bsp_mpu6050.h"

/* ---- DHT11 PE6 ---- */
#define DHT_PORT    GPIOE
#define DHT_PIN     GPIO_Pin_6
#define DHT_OUT_0() GPIO_ResetBits(DHT_PORT, DHT_PIN)
#define DHT_OUT_1() GPIO_SetBits(DHT_PORT, DHT_PIN)
#define DHT_IN()    GPIO_ReadInputDataBit(DHT_PORT, DHT_PIN)

#define DHT11_US_LOOP   (8U)
#define DHT_READ_MS     (2000U)
#define MPU_SAMPLE_MS   (15U)

/* K1 清零步数：PA0，按下高电平 */
#define KEY1_PORT   GPIOA
#define KEY1_PIN    GPIO_Pin_0
#define KEY1_READ() GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN)

/* 供 MPU6050 计步模块使用的全局毫秒计数 */
volatile uint32_t g_msTicks = 0U;

static uint8_t  s_temp = 0U, s_humi = 0U;
static uint8_t  s_dhtOk = 0U;
static uint8_t  s_mpuOk = 0U;
static uint32_t s_lastDhtMs = 0U;
static uint32_t s_lastMpuMs = 0U;
static uint32_t s_lastShownSteps = 0xFFFFFFFFU;

/*=============================================================================
 * 时基与延时
 *============================================================================*/
static void SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000U);   /* 1ms */
}

void SysTick_Handler(void)
{
    g_msTicks++;
}

static void Delay_Ms(uint32_t ms)
{
    uint32_t start = g_msTicks;
    while ((g_msTicks - start) < ms) {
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
 * 按键初始化（K1 清零步数）
 *============================================================================*/
static void KEY_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    g.GPIO_Pin = KEY1_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;   /* 外部 4.7K 下拉，按下为高 */
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &g);
}

/*=============================================================================
 * LCD 界面绘制
 *============================================================================*/
static void DrawHeader(const char *title)
{
    ILI9341_FillRect(0U, 0U, LCD_WIDTH - 1U, 42U, CLR_DARKBLUE);
    ILI9341_DrawString(14U, 13U, title, CLR_WHITE, CLR_DARKBLUE, 2U);
}

/** @brief 绘制静态框架（标题/卡片边框/标签），只调用一次 */
static void DrawFrame(void)
{
    ILI9341_Clear(CLR_BLACK);
    DrawHeader("SENSOR MONITOR");

    /* 温度卡片 */
    ILI9341_FillRect(12U, 54U, 150U, 126U, CLR_GRAY);
    ILI9341_FillRect(12U, 54U, 150U, 58U, CLR_RED);
    ILI9341_DrawString(26U, 66U, "TEMP", CLR_WHITE, CLR_GRAY, 1U);

    /* 湿度卡片 */
    ILI9341_FillRect(170U, 54U, 308U, 126U, CLR_GRAY);
    ILI9341_FillRect(170U, 54U, 308U, 58U, CLR_CYAN);
    ILI9341_DrawString(184U, 66U, "HUMI", CLR_WHITE, CLR_GRAY, 1U);

    /* 步数卡片 */
    ILI9341_FillRect(12U, 136U, 308U, 200U, CLR_GRAY);
    ILI9341_FillRect(12U, 136U, 308U, 140U, CLR_GREEN);
    ILI9341_DrawString(26U, 148U, "STEPS", CLR_WHITE, CLR_GRAY, 1U);

    /* 状态行 */
    ILI9341_DrawString(12U, 210U, "DHT11:", CLR_CYAN, CLR_BLACK, 1U);
    ILI9341_DrawString(84U, 210U, "--", CLR_GRAY, CLR_BLACK, 1U);
    ILI9341_DrawString(150U, 210U, "MPU:", CLR_CYAN, CLR_BLACK, 1U);
    ILI9341_DrawString(210U, 210U, "--", CLR_GRAY, CLR_BLACK, 1U);
    ILI9341_DrawString(12U, 226U, "K1: reset steps", CLR_GRAY, CLR_BLACK, 1U);
}

/* 把数值补成 2 位字符串 "xxC" / "xx%" */
static void Format2(uint8_t v, char suffix, char *out)
{
    out[0] = (char)('0' + (v / 10U) % 10U);
    out[1] = (char)('0' + (v % 10U));
    out[2] = suffix;
    out[3] = '\0';
}

/* 步数转十进制字符串（最多 6 位） */
static void FormatSteps(uint32_t n, char *out)
{
    char tmp[8];
    uint8_t i = 0U, j = 0U;

    if (n == 0U) {
        out[0] = '0'; out[1] = '\0';
        return;
    }
    while (n > 0U) {
        tmp[i++] = (char)('0' + (n % 10U));
        n /= 10U;
    }
    while (i > 0U) out[j++] = tmp[--i];
    out[j] = '\0';
}

/** @brief 刷新温湿度数值区域 */
static void DrawSensorValues(void)
{
    char s[4];

    Format2(s_temp, 'C', s);
    ILI9341_DrawString(30U, 92U, s, CLR_YELLOW, CLR_GRAY, 2U);
    Format2(s_humi, '%', s);
    ILI9341_DrawString(188U, 92U, s, CLR_CYAN, CLR_GRAY, 2U);
}

/** @brief 刷新步数数值区域（大号字，先清背景） */
static void DrawSteps(uint32_t steps)
{
    char s[8];
    uint16_t len = 0U;
    const char *p = s;

    FormatSteps(steps, s);
    while (*p++) len++;
    ILI9341_FillRect(20U, 166U, 300U, 198U, CLR_GRAY);
    ILI9341_DrawString((uint16_t)(20U + (280U - len * 18U) / 2U), 168U,
                       s, CLR_GREEN, CLR_GRAY, 2U);
}

/** @brief 刷新传感器状态行 */
static void DrawStatus(void)
{
    ILI9341_DrawString(84U, 210U, s_dhtOk ? "OK" : "ERR",
                       s_dhtOk ? CLR_GREEN : CLR_RED, CLR_BLACK, 1U);
    ILI9341_DrawString(210U, 210U, s_mpuOk ? "OK" : "ERR",
                       s_mpuOk ? CLR_GREEN : CLR_RED, CLR_BLACK, 1U);
}

/*=============================================================================
 * main
 *============================================================================*/
int main(void)
{
    uint8_t buf[5];
    int16_t ax, ay, az;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Init();

    KEY_Init();
    DHT11_Init();
    ILI9341_Init();
    s_mpuOk = MPU6050_Init();          /* 0=检测到 MPU6050 */

    Delay_Ms(1000U);                   /* 等待 DHT11 上电稳定 */

    s_dhtOk = (DHT11_Read(buf) == 0U) ? 1U : 0U;
    if (s_dhtOk) {
        s_humi = buf[0];
        s_temp = buf[2];
    }
    s_lastDhtMs = g_msTicks;
    s_lastMpuMs = g_msTicks;

    DrawFrame();
    DrawSensorValues();
    DrawStatus();
    DrawSteps(MPU6050_GetSteps());

    while (1) {
        /* K1：清零步数（软件消抖） */
        if (KEY1_READ() == Bit_SET) {
            Delay_Ms(20U);
            if (KEY1_READ() == Bit_SET) {
                MPU6050_ResetSteps();
                while (KEY1_READ() == Bit_SET) {
                    Delay_Ms(1U);
                }
                DrawSteps(0U);
            }
        }

        /* 每 15ms 采样 MPU6050 三轴加速度并计步 */
        if ((uint32_t)(g_msTicks - s_lastMpuMs) >= MPU_SAMPLE_MS) {
            s_lastMpuMs = g_msTicks;
            if (s_mpuOk) {
                MPU6050_ReadAccel(&ax, &ay, &az);
                (void)MPU6050_StepDetect(ax, ay, az);
            }
        }

        /* 步数变化则刷新显示 */
        if (MPU6050_GetSteps() != s_lastShownSteps) {
            s_lastShownSteps = MPU6050_GetSteps();
            DrawSteps(s_lastShownSteps);
        }

        /* 每 2s 读取 DHT11 并刷新温湿度 */
        if ((uint32_t)(g_msTicks - s_lastDhtMs) >= DHT_READ_MS) {
            s_lastDhtMs = g_msTicks;
            if (DHT11_Read(buf) == 0U) {
                s_dhtOk = 1U;
                s_humi = buf[0];
                s_temp = buf[2];
            } else {
                s_dhtOk = 0U;
            }
            DrawSensorValues();
            DrawStatus();
        }
    }
}
