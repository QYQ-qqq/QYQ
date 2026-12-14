#include "stm32f10x.h"
#include "misc.h"       /* EXTI / NVIC / USART 库函数在此声明 */

/*=============================================================================
 * 野火 F103 指南者：外部中断控制七色 LED 与蜂鸣器 + 串口收发（不使用任何定时器）
 *
 * 硬件：
 *   蜂鸣器 BEEP -> PA8，高电平响
 *   LED_R -> PB5、LED_G -> PB0、LED_B -> PB1，低电平点亮
 *   KEY1  -> PA0 (EXTI0)，按下高电平
 *   KEY2  -> PC13 (EXTI13)，按下高电平
 *   串口  -> USART1 TX=PA9 / RX=PA10，板载 CH340 接电脑 USB，波特率 115200
 *
 * 功能：
 *   1. K1 换色，K2 控制蜂鸣器响停（外部中断触发）
 *   2. 每次上电或按下开发板 NRST 复位键，串口向电脑发送 "reset"
 *   3. 电脑通过串口发来的数据原样回显
 *   4. 按键动作时串口上报状态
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

#define KEY_DEBOUNCE_CNT        (0x5000UL)      /* 软件消抖循环次数 */

/* 串口参数 */
#define UART_BAUD_RATE          115200U
#define UART_RX_BUF_SIZE        128U

/* 按键事件标志：中断中置位，主循环中处理 */
static volatile uint8_t s_key1Flag = 0U;
static volatile uint8_t s_key2Flag = 0U;

/* 串口接收环形缓冲区 */
static volatile uint8_t s_rxBuf[UART_RX_BUF_SIZE];
static volatile uint16_t s_rxHead = 0U;
static volatile uint16_t s_rxTail = 0U;

/*=============================================================================
 * 软件延时（不占用任何定时器）
 *============================================================================*/
static void Delay_Soft(uint32_t count)
{
    while (count--) {
        __NOP();
    }
}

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

/*=============================================================================
 * 按键 EXTI 外部中断初始化
 *   KEY1 -> PA0 -> EXTI_Line0
 *   KEY2 -> PC13 -> EXTI_Line13
 *============================================================================*/
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* AFIO 时钟必须打开才能配置 EXTI 与 IO 的映射 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PA0：浮空输入（外部 4.7K 下拉） */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PC13：浮空输入（外部 4.7K 下拉） */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* KEY1 -> EXTI0，上升沿触发 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    EXTI_InitStructure.EXTI_Line = EXTI_Line0;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    /* KEY2 -> EXTI13，上升沿触发 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);
    EXTI_InitStructure.EXTI_Line = EXTI_Line13;
    EXTI_Init(&EXTI_InitStructure);

    /* 打开两个中断通道 */
    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x01U;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_Init(&NVIC_InitStructure);
}

/*=============================================================================
 * USART1 初始化：115200 8N1，接收中断
 *   TX = PA9（复用推挽），RX = PA10（浮空输入）
 *============================================================================*/
static void USART1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PA9 -> USART1_TX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 -> USART1_RX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = UART_BAUD_RATE;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x02U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x01U;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/*=============================================================================
 * 串口发送函数（轮询 TXE 标志，不使用定时器）
 *============================================================================*/
static void USART1_SendByte(uint8_t byte)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
        /* 等待发送寄存器空 */
    }
    USART_SendData(USART1, byte);
}

static void USART1_SendString(const char *str)
{
    while (*str != '\0') {
        USART1_SendByte((uint8_t)(*str));
        str++;
    }
}

/*=============================================================================
 * 中断服务函数：按键消抖置标志 / 串口接收存环形缓冲区
 *============================================================================*/
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET) {
        Delay_Soft(KEY_DEBOUNCE_CNT);
        if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == Bit_SET) {
            s_key1Flag = 1U;
        }
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line13) != RESET) {
        Delay_Soft(KEY_DEBOUNCE_CNT);
        if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_13) == Bit_SET) {
            s_key2Flag = 1U;
        }
        EXTI_ClearITPendingBit(EXTI_Line13);
    }
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t data = (uint8_t)USART_ReceiveData(USART1);
        uint16_t next = (uint16_t)((s_rxHead + 1U) % UART_RX_BUF_SIZE);

        if (next != s_rxTail) {             /* 缓冲区未满则写入 */
            s_rxBuf[s_rxHead] = data;
            s_rxHead = next;
        }
    }
}

/*=============================================================================
 * 七色控制
 *============================================================================*/
typedef enum {
    LED_COLOR_RED = 0,          /* 红 */
    LED_COLOR_GREEN,            /* 绿 */
    LED_COLOR_BLUE,             /* 蓝 */
    LED_COLOR_RED_GREEN,        /* 红绿 */
    LED_COLOR_RED_BLUE,         /* 红蓝 */
    LED_COLOR_GREEN_BLUE,       /* 绿蓝 */
    LED_COLOR_RGB,              /* 红绿蓝 */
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

static const char *s_colorName[LED_COLOR_COUNT] = {
    "red", "green", "blue", "red+green", "red+blue",
    "green+blue", "white", "off"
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

/** @brief 把串口收到的字节原样回显给电脑 */
static void UART_Echo(void)
{
    while (s_rxTail != s_rxHead) {
        uint8_t data = s_rxBuf[s_rxTail];
        s_rxTail = (uint16_t)((s_rxTail + 1U) % UART_RX_BUF_SIZE);
        USART1_SendByte(data);
    }
}

/*=============================================================================
 * 主函数
 *============================================================================*/
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);   /* 2 位抢占 + 2 位响应 */

    Delay_Soft(0x1000UL);

    BEEP_Init();
    LED_RGB_Init();
    KEY_EXTI_Init();
    USART1_Init();

    LED_RGB_Set(0x00U);     /* 上电全灭 */
    BEEP_OFF();

    /* 每次上电 / 按下 NRST 复位键后，向电脑发送 reset */
    USART1_SendString("reset\r\n");

    while (1) {
        UART_Echo();        /* 回显串口收到的数据 */

        if (s_key1Flag) {
            s_key1Flag = 0U;
            s_colorIndex = (uint8_t)((s_colorIndex + 1U) % LED_COLOR_COUNT);
            LED_RGB_Set(s_colorTable[s_colorIndex]);
            USART1_SendString("LED: ");
            USART1_SendString(s_colorName[s_colorIndex]);
            USART1_SendString("\r\n");
        }

        if (s_key2Flag) {
            s_key2Flag = 0U;
            s_beepOn = (uint8_t)(!s_beepOn);
            if (s_beepOn) {
                BEEP_ON();
                USART1_SendString("BEEP: on\r\n");
            } else {
                BEEP_OFF();
                USART1_SendString("BEEP: off\r\n");
            }
        }
    }
}
