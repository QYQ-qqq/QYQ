/*=============================================================================
 * ILI9341 驱动（FSMC Bank1 NE1，16 位并口，野火指南者）
 *   RS=PD11(A16) CS=PD7(NE1) RD=PD4(NOE) WR=PD5(NWE) RST=PE1 BL=PD12
 *   D0-D15: PD14,PD15,PD0,PD1,PE7-PE15,PD8,PD9,PD10
 *============================================================================*/
#include "bsp_ili9341_lcd.h"
#include "font_8x16.h"

/* FSMC 地址：RS 接 A16，16 位总线 -> 命令/数据地址相差 (1<<17) */
#define LCD_CMD_ADDR     (*(volatile uint16_t *)0x60000000U)
#define LCD_DATA_ADDR    (*(volatile uint16_t *)0x60020000U)

/* 控制引脚 */
#define LCD_RST_PORT    GPIOE
#define LCD_RST_PIN     GPIO_Pin_1
#define LCD_BL_PORT     GPIOD
#define LCD_BL_PIN      GPIO_Pin_12

#define LCD_RST_LOW()   GPIO_ResetBits(LCD_RST_PORT, LCD_RST_PIN)
#define LCD_RST_HIGH()  GPIO_SetBits(LCD_RST_PORT, LCD_RST_PIN)
#define LCD_BL_ON()     GPIO_SetBits(LCD_BL_PORT, LCD_BL_PIN)
#define LCD_BL_OFF()    GPIO_ResetBits(LCD_BL_PORT, LCD_BL_PIN)

static void LCD_Delay(uint32_t n)
{
    volatile uint32_t i;
    while (n--) {
        i = 1000U;
        while (i--) {
            __NOP();
        }
    }
}

/** @brief 写命令 */
static void LCD_WriteCmd(uint16_t cmd)
{
    LCD_CMD_ADDR = cmd;
}

/** @brief 写数据 */
static void LCD_WriteData(uint16_t data)
{
    LCD_DATA_ADDR = data;
}

/** @brief FSMC GPIO 初始化（数据线 + 控制线） */
static void LCD_FSMC_GPIO_Init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_FSMC, ENABLE);

    /* PD: D0,D1,D2,D3,D13,D14,D15 + NOE/NWE/NE1/A16 + BL */
    g.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5 |
                 GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                 GPIO_Pin_11 | GPIO_Pin_14 | GPIO_Pin_15;
    g.GPIO_Mode = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &g);

    /* PE: D4-D12 (PE7..PE15) */
    g.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                 GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 |
                 GPIO_Pin_15;
    GPIO_Init(GPIOE, &g);

    /* 背光 PD12 普通推挽输出 */
    g.GPIO_Pin = LCD_BL_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LCD_BL_PORT, &g);
    LCD_BL_OFF();

    /* 复位 PE1 普通推挽输出 */
    g.GPIO_Pin = LCD_RST_PIN;
    GPIO_Init(LCD_RST_PORT, &g);
}

/** @brief FSMC Bank1 NOR/SRAM1 配置 */
static void LCD_FSMC_Init(void)
{
    FSMC_NORSRAMInitTypeDef  fsmc;
    FSMC_NORSRAMTimingInitTypeDef t;

    t.FSMC_AddressSetupTime      = 0x02U;
    t.FSMC_AddressHoldTime       = 0x00U;
    t.FSMC_DataSetupTime         = 0x05U;
    t.FSMC_BusTurnAroundDuration = 0x00U;
    t.FSMC_CLKDivision           = 0x00U;
    t.FSMC_DataLatency           = 0x00U;
    t.FSMC_AccessMode            = FSMC_AccessMode_B;

    fsmc.FSMC_Bank                  = FSMC_Bank1_NORSRAM1;
    fsmc.FSMC_DataAddressMux        = FSMC_DataAddressMux_Disable;
    fsmc.FSMC_MemoryType            = FSMC_MemoryType_NOR;
    fsmc.FSMC_MemoryDataWidth       = FSMC_MemoryDataWidth_16b;
    fsmc.FSMC_BurstAccessMode       = FSMC_BurstAccessMode_Disable;
    fsmc.FSMC_WaitSignalPolarity    = FSMC_WaitSignalPolarity_Low;
    fsmc.FSMC_WrapMode              = FSMC_WrapMode_Disable;
    fsmc.FSMC_WaitSignalActive      = FSMC_WaitSignalActive_BeforeWaitState;
    fsmc.FSMC_WriteOperation        = FSMC_WriteOperation_Enable;
    fsmc.FSMC_WaitSignal            = FSMC_WaitSignal_Disable;
    fsmc.FSMC_ExtendedMode          = FSMC_ExtendedMode_Disable;
    fsmc.FSMC_WriteBurst            = FSMC_WriteBurst_Disable;
    fsmc.FSMC_ReadWriteTimingStruct = &t;
    fsmc.FSMC_WriteTimingStruct     = &t;

    FSMC_NORSRAMInit(&fsmc);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/** @brief ILI9341 寄存器初始化 */
static void ILI9341_RegInit(void)
{
    LCD_RST_LOW();
    LCD_Delay(50U);
    LCD_RST_HIGH();
    LCD_Delay(120U);

    LCD_WriteCmd(0xCF); LCD_WriteData(0x00); LCD_WriteData(0x81); LCD_WriteData(0x30);
    LCD_WriteCmd(0xED); LCD_WriteData(0x64); LCD_WriteData(0x03); LCD_WriteData(0x12); LCD_WriteData(0x81);
    LCD_WriteCmd(0xE8); LCD_WriteData(0x85); LCD_WriteData(0x00); LCD_WriteData(0x78);
    LCD_WriteCmd(0xCB); LCD_WriteData(0x39); LCD_WriteData(0x2C); LCD_WriteData(0x00); LCD_WriteData(0x34); LCD_WriteData(0x02);
    LCD_WriteCmd(0xF7); LCD_WriteData(0x20);
    LCD_WriteCmd(0xEA); LCD_WriteData(0x00); LCD_WriteData(0x00);

    LCD_WriteCmd(0xC0); LCD_WriteData(0x1B);        /* Power control 1 */
    LCD_WriteCmd(0xC1); LCD_WriteData(0x12);        /* Power control 2 */
    LCD_WriteCmd(0xC5); LCD_WriteData(0x08); LCD_WriteData(0x26); /* VCOM */
    LCD_WriteCmd(0xC7); LCD_WriteData(0xB7);        /* VCOM offset */

    LCD_WriteCmd(0x36); LCD_WriteData(0x28);        /* MADCTL: 横屏 320x240 */
    LCD_WriteCmd(0x3A); LCD_WriteData(0x55);        /* 16bit/pixel */

    LCD_WriteCmd(0xB1); LCD_WriteData(0x00); LCD_WriteData(0x1A);
    LCD_WriteCmd(0xB2); LCD_WriteData(0x05); LCD_WriteData(0x05);
    LCD_WriteCmd(0xB3); LCD_WriteData(0x00); LCD_WriteData(0x12); LCD_WriteData(0x00); LCD_WriteData(0x12);
    LCD_WriteCmd(0xB4); LCD_WriteData(0x03);        /* dot inversion */
    LCD_WriteCmd(0xB6); LCD_WriteData(0x08); LCD_WriteData(0x82); LCD_WriteData(0x27);
    LCD_WriteCmd(0xF2); LCD_WriteData(0x00);        /* disable 3gamma */
    LCD_WriteCmd(0x26); LCD_WriteData(0x01);        /* gamma set */

    LCD_WriteCmd(0xE0);
    { uint16_t d[] = {0x0F,0x1F,0x1C,0x0B,0x0F,0x08,0x48,0xB8,0x34,0x05,0x0C,0x09,0x52,0x53,0x0F}; uint16_t i; for(i=0;i<15;i++) LCD_WriteData(d[i]); }
    LCD_WriteCmd(0xE1);
    { uint16_t d[] = {0x00,0x02,0x03,0x0E,0x09,0x15,0x37,0x48,0x09,0x12,0x0A,0x10,0x23,0x2D,0x0F}; uint16_t i; for(i=0;i<15;i++) LCD_WriteData(d[i]); }

    LCD_WriteCmd(0x11); LCD_Delay(120U);            /* sleep out */
    LCD_WriteCmd(0x29); LCD_Delay(50U);             /* display on */
}

void ILI9341_Init(void)
{
    LCD_FSMC_GPIO_Init();
    LCD_FSMC_Init();
    ILI9341_RegInit();
    ILI9341_Clear(CLR_BLACK);
    LCD_BL_ON();
}

void ILI9341_SetCursor(uint16_t x, uint16_t y)
{
    LCD_WriteCmd(0x2A);
    LCD_WriteData((uint16_t)(x >> 8)); LCD_WriteData((uint16_t)(x & 0xFF));
    LCD_WriteCmd(0x2B);
    LCD_WriteData((uint16_t)(y >> 8)); LCD_WriteData((uint16_t)(y & 0xFF));
}

void ILI9341_SetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    LCD_WriteCmd(0x2A);
    LCD_WriteData((uint16_t)(x0 >> 8)); LCD_WriteData((uint16_t)(x0 & 0xFF));
    LCD_WriteData((uint16_t)(x1 >> 8)); LCD_WriteData((uint16_t)(x1 & 0xFF));
    LCD_WriteCmd(0x2B);
    LCD_WriteData((uint16_t)(y0 >> 8)); LCD_WriteData((uint16_t)(y0 & 0xFF));
    LCD_WriteData((uint16_t)(y1 >> 8)); LCD_WriteData((uint16_t)(y1 & 0xFF));
}

void ILI9341_WriteRAM_Prepare(void)
{
    LCD_WriteCmd(0x2C);
}

void ILI9341_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    ILI9341_SetCursor(x, y);
    ILI9341_WriteRAM_Prepare();
    LCD_WriteData(color);
}

void ILI9341_FillRect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    uint32_t n;
    if (x0 > x1) { uint16_t t = x0; x0 = x1; x1 = t; }
    if (y0 > y1) { uint16_t t = y0; y0 = y1; y1 = t; }
    ILI9341_SetWindow(x0, y0, x1, y1);
    ILI9341_WriteRAM_Prepare();
    n = ((uint32_t)(x1 - x0 + 1U)) * ((uint32_t)(y1 - y0 + 1U));
    while (n--) {
        LCD_DATA_ADDR = color;
    }
}

void ILI9341_Clear(uint16_t color)
{
    ILI9341_FillRect(0U, 0U, LCD_WIDTH - 1U, LCD_HEIGHT - 1U, color);
}

/** @brief 画一个 8x16 字符，scale 为放大倍数 */
void ILI9341_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg, uint8_t scale)
{
    uint8_t row, col;
    uint16_t idx;
    uint8_t c = (uint8_t)ch;

    if (c < 0x20U || c > 0x7EU) c = '?';
    idx = (uint16_t)(c - 0x20U);

    for (row = 0U; row < 16U; row++) {
        uint8_t bits = g_font_8x16[idx][row];
        for (col = 0U; col < 8U; col++) {
            uint16_t px = (uint16_t)(x + col * scale);
            uint16_t py = (uint16_t)(y + row * scale);
            uint16_t cl = (bits & (uint8_t)(0x80U >> col)) ? color : bg;
            ILI9341_FillRect(px, py, (uint16_t)(px + scale - 1U),
                             (uint16_t)(py + scale - 1U), cl);
        }
    }
}

void ILI9341_DrawString(uint16_t x, uint16_t y, const char *str,
                        uint16_t color, uint16_t bg, uint8_t scale)
{
    uint16_t cx = x;
    while (*str) {
        ILI9341_DrawChar(cx, y, *str, color, bg, scale);
        cx = (uint16_t)(cx + 8U * scale + scale);
        str++;
    }
}
