#include "stm32f10x.h"
#include "misc.h"       /* EXTI / NVIC 库函数在此声明 */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/*=============================================================================
 * 野火 F103 指南者：FreeRTOS 多任务版（5 个子任务）
 *
 *   Task_LED    : 七色 LED 自动循环（FreeRTOS 节拍）+ 响应换色命令
 *   Task_BEEP   : 蜂鸣器响停（响应 K2 与串口命令 3/4）
 *   Task_Key    : 按键事件分发（K1 -> LED 队列，K2 -> BEEP 队列）
 *   Task_UART   : USART1 收发回显 + 命令 1/2/3/4 分发
 *   Task_DHT11  : 每 2 秒读取 DHT11 温湿度并上报电脑
 *
 * 硬件：
 *   蜂鸣器 BEEP -> PA8，高电平响、低电平停
 *   LED_R -> PB5、LED_G -> PB0、LED_B -> PB1，低电平点亮
 *   KEY1  -> PA0 (EXTI0)，按下高电平
 *   KEY2  -> PC13 (EXTI13)，按下高电平
 *   串口  -> USART1 TX=PA9 / RX=PA10，板载 CH340，115200 8N1
 *   DHT11 -> VCC 接 3V3、GND 接地、DATA(SDA/OUT) 接 PE6（单总线，需上拉电阻）
 *
 * 任务间通信（队列全部解耦，任务各管各的外设）：
 *   按键中断 --keyQueue-->  Task_Key --ledQueue-->  Task_LED
 *                                    --beepQueue--> Task_BEEP
 *   串口中断 --uartQueue--> Task_UART --ledQueue-->  Task_LED
 *                                     --beepQueue--> Task_BEEP
 *   uartMutex：保护串口发送，防止多任务输出交错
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

#define COLOR_HOLD_MS           (500U)          /* 每种颜色保持时间 */
#define COLOR_KEY_MS            (20U)           /* 按键软件消抖时间 */

#define UART_BAUD_RATE          115200U
#define UART_RX_QUEUE_LEN       128U
#define KEY_QUEUE_LEN           8U
#define LED_QUEUE_LEN           4U
#define BEEP_QUEUE_LEN          4U

/* DHT11 单总线：DATA = PE6 */
#define DHT11_GPIO_PORT         GPIOE
#define DHT11_GPIO_PIN          GPIO_Pin_6
#define DHT11_OUT_0()           GPIO_ResetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_OUT_1()           GPIO_SetBits(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_IN()              GPIO_ReadInputDataBit(DHT11_GPIO_PORT, DHT11_GPIO_PIN)
#define DHT11_REPORT_MS         (2000U)     /* 温湿度上报周期，单位 ms */
#define DHT11_US_LOOP           (8U)        /* us 延时循环系数（按 72MHz 估算） */

/* 任务优先级：数值越大优先级越高（configMAX_PRIORITIES = 5） */
#define PRIO_DHT11              4U
#define PRIO_KEY                3U
#define PRIO_UART               3U
#define PRIO_BEEP               2U
#define PRIO_LED                2U

/* LED 队列命令 */
#define LED_CMD_NEXT            1U   /* 下一色（K1），并恢复自动循环 */
#define LED_CMD_RED_ON          2U   /* 红灯亮并暂停自动循环（串口 1） */
#define LED_CMD_OFF             3U   /* 全灭并暂停自动循环（串口 2） */

/* BEEP 队列命令 */
#define BEEP_CMD_TOGGLE         1U   /* 响停翻转（K2） */
#define BEEP_CMD_ON             2U   /* 响（串口 3） */
#define BEEP_CMD_OFF            3U   /* 停（串口 4） */

/*=============================================================================
 * 全局对象与共享状态
 *============================================================================*/
static QueueHandle_t g_keyQueue;      /* 按键中断 -> Task_Key：1=K1, 2=K2 */
static QueueHandle_t g_uartQueue;     /* 串口中断 -> Task_UART：接收到的字节 */
static QueueHandle_t g_ledQueue;      /* Task_Key/UART -> Task_LED：LED 命令 */
static QueueHandle_t g_beepQueue;     /* Task_Key/UART -> Task_BEEP：蜂鸣器命令 */
static SemaphoreHandle_t g_uartMutex; /* 串口发送互斥锁 */

/* 以下状态只由各自的外设任务读写，其它任务通过队列命令间接控制 */
static uint8_t s_autoCycle  = 1U;     /* 仅 Task_LED 读写：七色自动循环使能 */
static uint8_t s_colorIndex = 0U;     /* 仅 Task_LED 读写：当前颜色索引 */
static uint8_t s_beepOn     = 0U;     /* 仅 Task_BEEP 读写：蜂鸣器当前状态 */

/*=============================================================================
 * 延时
 *   Delay_Us     : us 级软件空循环，DHT11 单总线时序用
 *   Delay_MsSoft : ms 级软件空循环，DHT11 起始信号用（不能被调度打断）
 *   其它延时一律用 FreeRTOS 的 vTaskDelay()
 *============================================================================*/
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

static void Delay_MsSoft(uint32_t ms)
{
    while (ms--) {
        Delay_Us(1000U);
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
 *   FreeRTOS 下中断优先级数值必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)
 *   才能在中断里调用 xQueueSendFromISR，因此统一用 5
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
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 5U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0U;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_Init(&NVIC_InitStructure);
}

/*=============================================================================
 * USART1 初始化：115200 8N1，接收中断（只发队列，不做处理）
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
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 6U;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0U;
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

/** @brief 底层发送字符串（调用方需持有互斥锁，或用于调度器启动前） */
static void USART1_SendString(const char *str)
{
    while (*str != '\0') {
        USART1_SendByte((uint8_t)(*str));
        str++;
    }
}

/** @brief 任务安全发送：加锁，避免多任务输出交错 */
static void UART_Print(const char *str)
{
    if (xSemaphoreTake(g_uartMutex, portMAX_DELAY) == pdTRUE) {
        USART1_SendString(str);
        xSemaphoreGive(g_uartMutex);
    }
}

/*=============================================================================
 * 中断服务函数：只往队列里投递事件，不做耗时处理
 *============================================================================*/
void EXTI0_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t key = 1U;

    if (EXTI_GetITStatus(EXTI_Line0) != RESET) {
        xQueueSendFromISR(g_keyQueue, &key, &xHigherPriorityTaskWoken);
        EXTI_ClearITPendingBit(EXTI_Line0);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void EXTI15_10_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint8_t key = 2U;

    if (EXTI_GetITStatus(EXTI_Line13) != RESET) {
        xQueueSendFromISR(g_keyQueue, &key, &xHigherPriorityTaskWoken);
        EXTI_ClearITPendingBit(EXTI_Line13);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void USART1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t data = (uint8_t)USART_ReceiveData(USART1);
        xQueueSendFromISR(g_uartQueue, &data, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/*=============================================================================
 * 七色掩码表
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

/** @brief 按掩码设置三色灯，bit0=红 bit1=绿 bit2=蓝，置 1 为点亮 */
static void LED_RGB_Set(uint8_t mask)
{
    if (mask & COLOR_BIT_R) { LED_R_ON(); } else { LED_R_OFF(); }
    if (mask & COLOR_BIT_G) { LED_G_ON(); } else { LED_G_OFF(); }
    if (mask & COLOR_BIT_B) { LED_B_ON(); } else { LED_B_OFF(); }
}

/** @brief 上报当前颜色名（仅 Task_LED 调用） */
static void LED_Report(void)
{
    if (xSemaphoreTake(g_uartMutex, portMAX_DELAY) == pdTRUE) {
        USART1_SendString("LED: ");
        USART1_SendString(s_colorName[s_colorIndex]);
        USART1_SendString("\r\n");
        xSemaphoreGive(g_uartMutex);
    }
}

/*=============================================================================
 * DHT11 温湿度传感器（单总线 DATA = PE6）
 *============================================================================*/
static void DHT11_Mode_Out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

static void DHT11_Mode_In(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = DHT11_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_GPIO_PORT, &GPIO_InitStructure);
}

static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    DHT11_Mode_Out();
    DHT11_OUT_1();                  /* 空闲时总线保持高电平 */
}

/** @brief 等待 DHT 把总线拉到指定电平，带超时保护；retval 0=成功 1=超时 */
static uint8_t DHT11_WaitLevel(uint8_t level, uint16_t us)
{
    while (DHT11_IN() != level) {
        if (us-- == 0U) {
            return 1U;
        }
        Delay_Us(1U);
    }
    return 0U;
}

/** @brief 读 1 字节（MSB 先） */
static uint8_t DHT11_ReadByte(void)
{
    uint8_t i;
    uint8_t byte = 0U;

    for (i = 0U; i < 8U; i++) {
        if (DHT11_WaitLevel(Bit_SET, 100U) != 0U) {   /* 等每位 50us 低电平结束 */
            break;
        }
        Delay_Us(40U);                                /* 40us 后采样区分 0/1 */
        byte <<= 1;
        if (DHT11_IN() == Bit_SET) {
            byte |= 0x01U;
        }
        if (DHT11_WaitLevel(Bit_RESET, 100U) != 0U) { /* 等本bit高电平结束 */
            break;
        }
    }
    return byte;
}

/** @brief 读取 DHT11 完整一帧（调用前需挂起调度器保证时序） */
static uint8_t DHT11_ReadData(uint8_t *buf)
{
    uint8_t i;
    uint8_t check;

    /* 主机发起始信号：拉低 20ms（规格 18~30ms） */
    DHT11_Mode_Out();
    DHT11_OUT_0();
    Delay_MsSoft(20U);
    DHT11_OUT_1();
    Delay_Us(30U);                  /* 拉高 20~40us */
    DHT11_Mode_In();                /* 切输入，等待 DHT 响应 */

    /* DHT 响应：80us 低 + 80us 高 */
    if (DHT11_WaitLevel(Bit_RESET, 100U) != 0U) {
        return 1U;
    }
    if (DHT11_WaitLevel(Bit_SET, 100U) != 0U) {
        return 1U;
    }

    /* 连续读 5 字节 */
    for (i = 0U; i < 5U; i++) {
        buf[i] = DHT11_ReadByte();
    }

    check = (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]);
    if (check != buf[4]) {
        return 1U;
    }
    return 0U;
}

/** @brief 把温湿度上报到电脑串口，格式：Temp:29C Humi:16% */
static void DHT11_Report(const uint8_t *buf)
{
    uint8_t humi = buf[0];
    uint8_t temp = buf[2];
    uint8_t neg  = (uint8_t)(buf[3] & 0x80U);
    char line[40];
    char *p = line;

    *p++ = 'T'; *p++ = 'e'; *p++ = 'm'; *p++ = 'p'; *p++ = ':';
    if (neg) { *p++ = '-'; }
    *p++ = (char)('0' + (temp / 10U) % 10U);
    *p++ = (char)('0' + (temp % 10U));
    *p++ = 'C'; *p++ = ' '; *p++ = 'H'; *p++ = 'u'; *p++ = 'm'; *p++ = 'i'; *p++ = ':';
    *p++ = (char)('0' + (humi / 10U) % 10U);
    *p++ = (char)('0' + (humi % 10U));
    *p++ = '%'; *p++ = '\r'; *p++ = '\n'; *p = '\0';

    UART_Print(line);
}

/*=============================================================================
 * 子任务 1/5：LED 七色自动循环 + 处理换色命令
 *   用 xQueueReceive 的超时代替 vTaskDelay：超时=到时间自动换色，
 *   收到命令=立即响应（K1 换色 / 串口 1 红灯亮 / 串口 2 全灭）
 *============================================================================*/
static void Task_LED(void *pvParameters)
{
    uint8_t cmd;

    (void)pvParameters;

    while (1) {
        if (xQueueReceive(g_ledQueue, &cmd, pdMS_TO_TICKS(COLOR_HOLD_MS)) == pdTRUE) {
            switch (cmd) {
                case LED_CMD_NEXT:                  /* K1：下一色，恢复自动循环 */
                    s_autoCycle = 1U;
                    s_colorIndex = (uint8_t)((s_colorIndex + 1U) % LED_COLOR_COUNT);
                    LED_RGB_Set(s_colorTable[s_colorIndex]);
                    LED_Report();
                    break;

                case LED_CMD_RED_ON:                /* 串口 1：红灯亮，暂停自动循环 */
                    s_autoCycle = 0U;
                    s_colorIndex = LED_COLOR_RED;
                    LED_RGB_Set(COLOR_BIT_R);
                    UART_Print("RED ON\r\n");
                    break;

                case LED_CMD_OFF:                   /* 串口 2：全灭，暂停自动循环 */
                    s_autoCycle = 0U;
                    s_colorIndex = LED_COLOR_OFF;
                    LED_RGB_Set(0x00U);
                    UART_Print("RED OFF\r\n");
                    break;

                default:
                    break;
            }
        } else {
            /* 超时：自动换色时间到 */
            if (s_autoCycle) {
                s_colorIndex = (uint8_t)((s_colorIndex + 1U) % LED_COLOR_COUNT);
                LED_RGB_Set(s_colorTable[s_colorIndex]);
            }
        }
    }
}

/*=============================================================================
 * 子任务 2/5：蜂鸣器控制（响应 K2 翻转 / 串口 3 响 / 串口 4 停）
 *============================================================================*/
static void Task_BEEP(void *pvParameters)
{
    uint8_t cmd;

    (void)pvParameters;

    while (1) {
        if (xQueueReceive(g_beepQueue, &cmd, portMAX_DELAY) == pdTRUE) {
            if (cmd == BEEP_CMD_TOGGLE) {
                s_beepOn = (uint8_t)(!s_beepOn);
                if (s_beepOn) {
                    BEEP_ON();
                    UART_Print("BEEP: on\r\n");
                } else {
                    BEEP_OFF();
                    UART_Print("BEEP: off\r\n");
                }
            } else if (cmd == BEEP_CMD_ON) {
                s_beepOn = 1U;
                BEEP_ON();
                UART_Print("BEEP ON\r\n");
            } else if (cmd == BEEP_CMD_OFF) {
                s_beepOn = 0U;
                BEEP_OFF();
                UART_Print("BEEP OFF\r\n");
            }
        }
    }
}

/*=============================================================================
 * 子任务 3/5：按键处理（K1 -> LED 队列，K2 -> BEEP 队列）
 *   中断只投递键值，消抖与确认放在任务里做
 *============================================================================*/
static void Task_Key(void *pvParameters)
{
    uint8_t key;
    uint8_t cmd;

    (void)pvParameters;

    while (1) {
        if (xQueueReceive(g_keyQueue, &key, portMAX_DELAY) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(COLOR_KEY_MS));   /* 任务里消抖 */

            if ((key == 1U) &&
                (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0) == Bit_SET)) {
                cmd = LED_CMD_NEXT;                    /* K1：换下一色 */
                xQueueSend(g_ledQueue, &cmd, 0U);
            } else if ((key == 2U) &&
                       (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_13) == Bit_SET)) {
                cmd = BEEP_CMD_TOGGLE;                 /* K2：蜂鸣器翻转 */
                xQueueSend(g_beepQueue, &cmd, 0U);
            }
        }
    }
}

/*=============================================================================
 * 子任务 4/5：串口收发与命令分发
 *   1=红灯亮 / 2=红灯灭 / 3=蜂鸣器响 / 4=蜂鸣器不响，其它字符原样回显
 *============================================================================*/
static void Task_UART(void *pvParameters)
{
    uint8_t data;
    uint8_t cmd;

    (void)pvParameters;

    while (1) {
        if (xQueueReceive(g_uartQueue, &data, portMAX_DELAY) == pdTRUE) {
            switch (data) {
                case '1':                           /* 红灯亮 */
                    cmd = LED_CMD_RED_ON;
                    xQueueSend(g_ledQueue, &cmd, 0U);
                    break;

                case '2':                           /* 红灯灭（全灭） */
                    cmd = LED_CMD_OFF;
                    xQueueSend(g_ledQueue, &cmd, 0U);
                    break;

                case '3':                           /* 蜂鸣器响 */
                    cmd = BEEP_CMD_ON;
                    xQueueSend(g_beepQueue, &cmd, 0U);
                    break;

                case '4':                           /* 蜂鸣器不响 */
                    cmd = BEEP_CMD_OFF;
                    xQueueSend(g_beepQueue, &cmd, 0U);
                    break;

                default:                            /* 非命令字符原样回显 */
                    if (xSemaphoreTake(g_uartMutex, portMAX_DELAY) == pdTRUE) {
                        USART1_SendByte(data);
                        xSemaphoreGive(g_uartMutex);
                    }
                    break;
            }
        }
    }
}

/*=============================================================================
 * 子任务 5/5：DHT11 温湿度采集 + 上报（每 2 秒一次）
 *============================================================================*/
static void Task_DHT11(void *pvParameters)
{
    uint8_t dhtBuf[5];

    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(1100U));    /* 等待 DHT11 上电稳定 */

    while (1) {
        uint8_t ok;

        /* 挂起调度器：保证单总线 us 级时序不被任务切换打断（中断仍可响应） */
        vTaskSuspendAll();
        ok = DHT11_ReadData(dhtBuf);
        xTaskResumeAll();

        if (ok == 0U) {
            DHT11_Report(dhtBuf);
        } else {
            UART_Print("DHT11 ERROR\r\n");
        }

        vTaskDelay(pdMS_TO_TICKS(DHT11_REPORT_MS));
    }
}

/*=============================================================================
 * 主函数：初始化硬件、创建队列与 5 个任务、启动调度器
 *============================================================================*/
int main(void)
{
    /* FreeRTOS 要求：全部 4 位用于抢占优先级，无子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    BEEP_Init();
    LED_RGB_Init();
    KEY_EXTI_Init();
    USART1_Init();
    DHT11_Init();

    LED_RGB_Set(0x00U);             /* 上电全灭 */
    BEEP_OFF();

    /* 创建任务间通信对象 */
    g_keyQueue   = xQueueCreate(KEY_QUEUE_LEN,  sizeof(uint8_t));
    g_uartQueue  = xQueueCreate(UART_RX_QUEUE_LEN, sizeof(uint8_t));
    g_ledQueue   = xQueueCreate(LED_QUEUE_LEN,  sizeof(uint8_t));
    g_beepQueue  = xQueueCreate(BEEP_QUEUE_LEN, sizeof(uint8_t));
    g_uartMutex  = xSemaphoreCreateMutex();
    configASSERT(g_keyQueue  != NULL);
    configASSERT(g_uartQueue != NULL);
    configASSERT(g_ledQueue  != NULL);
    configASSERT(g_beepQueue != NULL);
    configASSERT(g_uartMutex != NULL);

    /* 调度器启动前直接发标题，无需互斥 */
    USART1_SendString("==== Task08 DHT11 -> USART1 -> PC (FreeRTOS 5 tasks) ====\r\n");
    USART1_SendString("Baud 115200 8-N-1. Sampling DHT11 every 2 seconds.\r\n");
    USART1_SendString("K1 toggles LED, K2 toggles BEEP, UART cmd 1/2/3/4.\r\n");

    /* 创建 5 个子任务 */
    xTaskCreate(Task_DHT11, "DHT11", 256U, NULL, PRIO_DHT11, NULL);
    xTaskCreate(Task_Key,   "Key",   128U, NULL, PRIO_KEY,   NULL);
    xTaskCreate(Task_UART,  "UART",  256U, NULL, PRIO_UART,  NULL);
    xTaskCreate(Task_BEEP,  "BEEP",  128U, NULL, PRIO_BEEP,  NULL);
    xTaskCreate(Task_LED,   "LED",   128U, NULL, PRIO_LED,   NULL);

    vTaskStartScheduler();          /* 启动调度器，之后本函数不会返回 */

    for (;;) {
        /* 调度器启动失败才会到这里 */
    }
}
