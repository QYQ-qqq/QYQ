#include "stm32f10x.h"
#include "misc.h"       /* NVIC / SysTick 库函数在此声明 */

/*=============================================================================
 * 野火 F103 指南者：SysTick 时基 + 串口数字命令控制红灯与蜂鸣器
 *
 * 硬件：
 *   蜂鸣器 BEEP -> PA8，高电平响、低电平停
 *   红灯   LED_R -> PB5，低电平亮、高电平灭
 *   串口  -> USART1 TX=PA9 / RX=PA10，板载 CH340 接电脑 USB，115200 8N1
 *
 * 串口命令（串口助手勾选"发送新行"或直接发单个字符均可）：
 *   发 1 -> 红灯亮
 *   发 2 -> 红灯灭
 *   发 3 -> 蜂鸣器响
 *   发 4 -> 蜂鸣器不响
 *   其它字符忽略，并把收到的字符原样回显
 *
 * 时基：SysTick 每 1ms 中断一次，Delay_Ms() 基于该时基实现，不占用通用定时器。
 *============================================================================*/

/* 蜂鸣器：高电平响 */
#define BEEP_ON()               GPIO_SetBits(GPIOA, GPIO_Pin_8)
#define BEEP_OFF()              GPIO_ResetBits(GPIOA, GPIO_Pin_8)

/* 红灯：低电平点亮 */
#define LED_R_ON()              GPIO_ResetBits(GPIOB, GPIO_Pin_5)
#define LED_R_OFF()             GPIO_SetBits(GPIOB, GPIO_Pin_5)

#define UART_BAUD_RATE          115200U
#define UART_RX_BUF_SIZE        64U

/* SysTick 毫秒计数器：中断中自增，Delay_Ms 读取 */
static volatile uint32_t s_msTicks = 0U;

/* 串口接收环形缓冲区 */
static volatile uint8_t  s_rxBuf[UART_RX_BUF_SIZE];
static volatile uint16_t s_rxHead = 0U;
static volatile uint16_t s_rxTail = 0U;

/*=============================================================================
 * SysTick 时基：1ms 中断，提供 Delay_Ms()
 *============================================================================*/
static void SysTick_Init(void)
{
    /* SystemCoreClock/1000 -> 1ms 一次；函数内部已开启中断并启动计数 */
    SysTick_Config(SystemCoreClock / 1000U);
}

/** @brief 毫秒延时，基于 SysTick 中断累加的 s_msTicks */
static void Delay_Ms(uint32_t ms)
{
    uint32_t start = s_msTicks;
    while ((s_msTicks - start) < ms) {
        /* 等待 SysTick 中断推进计数 */
    }
}

void SysTick_Handler(void)
{
    s_msTicks++;
}

/*=============================================================================
 * 红灯 / 蜂鸣器 GPIO 初始化
 *============================================================================*/
static void LED_Beep_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* PA8 蜂鸣器 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    BEEP_OFF();

    /* PB5 红灯：先拉高再配置，避免初始化瞬间误亮 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_SetBits(GPIOB, GPIO_Pin_5);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    LED_R_OFF();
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
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x01U;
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
 * 命令处理：1 红灯亮 / 2 红灯灭 / 3 蜂鸣器响 / 4 蜂鸣器不响
 *============================================================================*/
static void Command_Process(uint8_t cmd)
{
    switch (cmd) {
        case '1':
            LED_R_ON();
            USART1_SendString("RED ON\r\n");
            break;

        case '2':
            LED_R_OFF();
            USART1_SendString("RED OFF\r\n");
            break;

        case '3':
            BEEP_ON();
            USART1_SendString("BEEP ON\r\n");
            break;

        case '4':
            BEEP_OFF();
            USART1_SendString("BEEP OFF\r\n");
            break;

        default:                            /* 非命令字符原样回显 */
            USART1_SendByte(cmd);
            break;
    }
}

/*=============================================================================
 * 主函数
 *============================================================================*/
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    SysTick_Init();                 /* 1ms 时基，先启动供后面延时使用 */

    LED_Beep_Init();
    USART1_Init();

    Delay_Ms(100U);                 /* 用 SysTick 延时等待硬件稳定 */

    USART1_SendString("ready\r\n"); /* 上电/复位提示 */

    while (1) {
        if (s_rxTail != s_rxHead) {
            uint8_t cmd = s_rxBuf[s_rxTail];
            s_rxTail = (uint16_t)((s_rxTail + 1U) % UART_RX_BUF_SIZE);
            Command_Process(cmd);
            Delay_Ms(2U);           /* 每条命令后留 2ms 间隔，避免连续字符挤在一起 */
        }
    }
}
