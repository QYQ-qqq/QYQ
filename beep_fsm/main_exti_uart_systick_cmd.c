#include "stm32f10x.h"
#include "misc.h"       /* EXTI / NVIC / SysTick 库函数在此声明 */

/*=============================================================================
 * 野火 F103 指南者：中断按键 + 串口收发 + SysTick 自动七色 + 串口数字命令
 *   —— 在 main_exti_uart_systick.c 基础上，增加串口发 1/2/3/4 控制
 *
 * 硬件：
 *   蜂鸣器 BEEP -> PA8，高电平响、低电平停
 *   LED_R -> PB5、LED_G -> PB0、LED_B -> PB1，低电平点亮
 *   KEY1  -> PA0 (EXTI0)，按下高电平
 *   KEY2  -> PC13 (EXTI13)，按下高电平
 *   串口  -> USART1 TX=PA9 / RX=PA10，板载 CH340，115200 8N1
 *
 * 功能：
 *   1. SysTick 1ms 时基驱动七色 LED 自动循环，每色保持 COLOR_HOLD_MS
 *   2. K1(EXTI0)：手动换色并恢复自动循环；K2(EXTI13)：蜂鸣器响停
 *   3. 串口收发：上电/按 NRST 发 "reset"；收到数据原样回显或按命令执行
 *   4. 串口数字命令：
 *        发 1 -> 红灯亮（暂停自动循环，红灯保持亮）
 *        发 2 -> 红灯灭（全灭）
 *        发 3 -> 蜂鸣器响
 *        发 4 -> 蜂鸣器不响
 *      收到 1/2 后自动循环暂停，按 K1 可恢复自动循环
 *   5. 未使用任何通用定时器 TIM
 *============================================================================*/

/* 蜂鸣器：高电平响 */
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

#define KEY_DEBOUNCE_CNT        (0x5000UL)      /* 中断内软件消抖循环次数 */
#define COLOR_HOLD_MS           (500U)          /* 每种颜色保持时间（SysTick 驱动） */

#define UART_BAUD_RATE          115200U
#define UART_RX_BUF_SIZE        128U

/* SysTick 毫秒计数器 */
static volatile uint32_t s_msTicks = 0U;

/* 按键事件标志：中断置位，主循环处理 */
static volatile uint8_t s_key1Flag = 0U;
static volatile uint8_t s_key2Flag = 0U;

/* 自动循环使能：收到 1/2 命令后置 0，按 K1 恢复为 1 */
static uint8_t s_autoCycle = 1U;

/* 串口接收环形缓冲区 */
static volatile uint8_t  s_rxBuf[UART_RX_BUF_SIZE];
static volatile uint16_t s_rxHead = 0U;
static volatile uint16_t s_rxTail = 0U;

/*=============================================================================
 * 延时
 *   Delay_Soft：纯软件空循环，供中断内消抖用（避免在中断里依赖 SysTick 计数）
 *   Delay_Ms  ：基于 SysTick 时基，供主流程使用
 *============================================================================*/
static void Delay_Soft(uint32_t count)
{
    while (count--) {
        __NOP();
    }
}

static void Delay_Ms(uint32_t ms)
{
    uint32_t start = s_msTicks;
    while ((s_msTicks - start) < ms) {
        /* 等待 SysTick 中断推进计数 */
    }
}

/*=============================================================================
 * SysTick：1ms 时基
 *============================================================================*/
static void SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000U);
}

void SysTick_Handler(void)
{
    s_msTicks++;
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
 *============================================================================*/
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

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
 * 中断服务函数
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
    LED_COLOR_RGB,              /* 红绿蓝（白） */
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

/** @brief 上报当前颜色名 */
static void Report_Color(void)
{
    USART1_SendString("LED: ");
    USART1_SendString(s_colorName[s_colorIndex]);
    USART1_SendString("\r\n");
}

/*=============================================================================
 * 串口命令处理：1 红灯亮 / 2 红灯灭 / 3 蜂鸣器响 / 4 蜂鸣器不响
 *   非命令字符原样回显
 *============================================================================*/
static void UART_Command_Process(uint8_t data)
{
    switch (data) {
        case '1':                           /* 红灯亮，暂停自动循环 */
            s_autoCycle = 0U;
            LED_RGB_Set(COLOR_BIT_R);
            USART1_SendString("RED ON\r\n");
            break;

        case '2':                           /* 红灯灭（全灭） */
            s_autoCycle = 0U;
            LED_RGB_Set(0x00U);
            USART1_SendString("RED OFF\r\n");
            break;

        case '3':                           /* 蜂鸣器响 */
            BEEP_ON();
            USART1_SendString("BEEP ON\r\n");
            break;

        case '4':                           /* 蜂鸣器不响 */
            BEEP_OFF();
            USART1_SendString("BEEP OFF\r\n");
            break;

        default:                            /* 非命令字符原样回显 */
            USART1_SendByte(data);
            break;
    }
}

/*=============================================================================
 * 主函数
 *============================================================================*/
int main(void)
{
    uint32_t lastSwitchMs;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    SysTick_Init();                 /* 启动 1ms 时基 */

    BEEP_Init();
    LED_RGB_Init();
    KEY_EXTI_Init();
    USART1_Init();

    Delay_Ms(100U);                 /* 等待硬件稳定 */

    LED_RGB_Set(0x00U);             /* 上电全灭 */
    BEEP_OFF();

    USART1_SendString("reset\r\n"); /* 上电 / 按 NRST 发送 */

    lastSwitchMs = s_msTicks;

    while (1) {
        /* 处理串口收到的数据：数字命令执行动作，其它字符回显 */
        while (s_rxTail != s_rxHead) {
            uint8_t data = s_rxBuf[s_rxTail];
            s_rxTail = (uint16_t)((s_rxTail + 1U) % UART_RX_BUF_SIZE);
            UART_Command_Process(data);
        }

        /* SysTick 定时自动换色（收到 1/2 命令暂停，K1 可恢复） */
        if (s_autoCycle && (uint32_t)(s_msTicks - lastSwitchMs) >= COLOR_HOLD_MS) {
            lastSwitchMs = s_msTicks;
            s_colorIndex = (uint8_t)((s_colorIndex + 1U) % LED_COLOR_COUNT);
            LED_RGB_Set(s_colorTable[s_colorIndex]);
            Report_Color();
        }

        /* K1：手动换下一色，并恢复自动循环、重置计时 */
        if (s_key1Flag) {
            s_key1Flag = 0U;
            s_autoCycle = 1U;
            s_colorIndex = (uint8_t)((s_colorIndex + 1U) % LED_COLOR_COUNT);
            LED_RGB_Set(s_colorTable[s_colorIndex]);
            lastSwitchMs = s_msTicks;
            Report_Color();
        }

        /* K2：蜂鸣器响停 */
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
