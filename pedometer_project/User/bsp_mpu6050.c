/*=============================================================================
 * MPU6050 驱动：软件模拟 IIC（SCL=PB6 / SDA=PB7），不占用硬件 IIC
 * 含三轴加速度读取 + 晃动计步（差分 + 滞回 + 最小间隔防抖）
 *============================================================================*/
#include "bsp_mpu6050.h"

/* 软件 IIC 延时：72MHz 下约 5us/次循环，可按实际调整 */
static void IIC_Delay(void)
{
    volatile uint8_t i = 8U;
    while (i--) {
        __NOP();
    }
}

#define SCL_HIGH()  GPIO_SetBits(MPU_IIC_PORT, MPU_IIC_SCL_PIN)
#define SCL_LOW()   GPIO_ResetBits(MPU_IIC_PORT, MPU_IIC_SCL_PIN)
#define SDA_HIGH()  GPIO_SetBits(MPU_IIC_PORT, MPU_IIC_SDA_PIN)
#define SDA_LOW()   GPIO_ResetBits(MPU_IIC_PORT, MPU_IIC_SDA_PIN)
#define SDA_READ()  GPIO_ReadInputDataBit(MPU_IIC_PORT, MPU_IIC_SDA_PIN)

/* SDA 切换为输入（浮空，释放总线） */
static void SDA_Mode_In(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = MPU_IIC_SDA_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_PORT, &g);
}

/* SDA 切换为开漏输出（模拟 IIC 需外接/内部上拉） */
static void SDA_Mode_Out(void)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin = MPU_IIC_SDA_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_OD;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_PORT, &g);
}

static void IIC_InitGpio(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* SCL 推挽输出；SDA 初始设为开漏输出（后续动态切换） */
    g.GPIO_Pin = MPU_IIC_SCL_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_PORT, &g);

    SDA_Mode_Out();
    SCL_HIGH();
    SDA_HIGH();
}

static void IIC_Start(void)
{
    SDA_Mode_Out();
    SDA_HIGH();
    SCL_HIGH();
    IIC_Delay();
    SDA_LOW();
    IIC_Delay();
    SCL_LOW();
}

static void IIC_Stop(void)
{
    SDA_Mode_Out();
    SCL_LOW();
    SDA_LOW();
    IIC_Delay();
    SCL_HIGH();
    IIC_Delay();
    SDA_HIGH();
}

/* 等待应答：0=有 ACK，1=无 ACK（超时） */
static uint8_t IIC_WaitAck(void)
{
    uint16_t t = 0U;
    SDA_Mode_In();
    SCL_HIGH();
    IIC_Delay();
    while (SDA_READ() != Bit_RESET) {
        if (++t > 500U) {
            SCL_LOW();
            return 1U;
        }
    }
    SCL_LOW();
    return 0U;
}

static void IIC_SendAck(uint8_t ack)
{
    SDA_Mode_Out();
    if (ack) SDA_HIGH();
    else SDA_LOW();
    IIC_Delay();
    SCL_HIGH();
    IIC_Delay();
    SCL_LOW();
}

static void IIC_SendByte(uint8_t byte)
{
    uint8_t i;
    SDA_Mode_Out();
    for (i = 0U; i < 8U; i++) {
        SCL_LOW();
        if (byte & 0x80U) SDA_HIGH();
        else SDA_LOW();
        IIC_Delay();
        SCL_HIGH();
        IIC_Delay();
        byte <<= 1;
    }
    SCL_LOW();
}

static uint8_t IIC_ReadByte(void)
{
    uint8_t i, byte = 0U;
    SDA_Mode_In();
    for (i = 0U; i < 8U; i++) {
        byte <<= 1;
        SCL_LOW();
        IIC_Delay();
        SCL_HIGH();
        IIC_Delay();
        if (SDA_READ() == Bit_SET) byte |= 0x01U;
    }
    SCL_LOW();
    return byte;
}

/* 写单个寄存器 */
static void MPU_WriteReg(uint8_t reg, uint8_t data)
{
    IIC_Start();
    IIC_SendByte(MPU6050_ADDR_WRITE);
    IIC_WaitAck();
    IIC_SendByte(reg);
    IIC_WaitAck();
    IIC_SendByte(data);
    IIC_WaitAck();
    IIC_Stop();
}

/* 读多个寄存器（连续读） */
static void MPU_ReadRegs(uint8_t reg, uint8_t len, uint8_t *buf)
{
    uint8_t i;
    IIC_Start();
    IIC_SendByte(MPU6050_ADDR_WRITE);
    IIC_WaitAck();
    IIC_SendByte(reg);
    IIC_WaitAck();

    IIC_Start();                       /* 重复起始信号 */
    IIC_SendByte(MPU6050_ADDR_READ);
    IIC_WaitAck();
    for (i = 0U; i < len; i++) {
        buf[i] = IIC_ReadByte();
        if (i < (len - 1U)) IIC_SendAck(0U);  /* 继续：ACK */
        else IIC_SendAck(1U);                 /* 最后一个：NACK */
    }
    IIC_Stop();
}

uint8_t MPU6050_Init(void)
{
    uint8_t id = 0U;

    IIC_InitGpio();

    /* 软件延时等待上电稳定（无需 SysTick） */
    {
        volatile uint32_t d = 100000U;
        while (d--) { __NOP(); }
    }

    /* 先读 WHO_AM_I 检测器件是否存在，正常应为 0x34 */
    MPU_ReadRegs(MPU_REG_WHO_AM_I, 1U, &id);
    if (id != 0x34U) return 1U;

    MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x00U);   /* 唤醒，使用内部 8MHz 振荡器 */
    MPU_WriteReg(MPU_REG_SMPLRT_DIV, 0x07U);   /* 采样率分频 ~125Hz */
    MPU_WriteReg(MPU_REG_CONFIG, 0x06U);       /* DLPF 配置 */
    MPU_WriteReg(MPU_REG_GYRO_CONFIG, 0x00U);  /* 陀螺量程 ±250dps */
    MPU_WriteReg(MPU_REG_ACCEL_CONFIG, 0x00U); /* 加速度量程 ±2g */

    return 0U;
}

void MPU6050_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];

    MPU_ReadRegs(MPU_REG_ACCEL_XOUT_H, 6U, buf);
    *ax = (int16_t)(((int16_t)buf[0] << 8) | buf[1]);
    *ay = (int16_t)(((int16_t)buf[2] << 8) | buf[3]);
    *az = (int16_t)(((int16_t)buf[4] << 8) | buf[5]);
}

/*----- 计步：差分 + 滞回 + 最小间隔防抖 -----*/
#define STEP_DIFF_TH         6000U    /* 三轴差分之和超过该值视为一次明显晃动 */
#define STEP_QUIET_TH        2500U    /* 低于该值认为恢复静止，允许下一次计步 */
#define STEP_MIN_INTERVAL_MS 250U     /* 两步最小间隔，防抖动重复计数 */

static uint32_t s_steps = 0U;
static int16_t  s_prevAx = 0, s_prevAy = 0, s_prevAz = 0;
static uint8_t  s_moving = 0U;         /* 当前是否处于“活动”状态（滞回） */
static uint32_t s_lastStepMs = 0U;
static uint8_t  s_hasPrev = 0U;

/* 由 main.c 提供的毫秒计数器外部声明 */
extern volatile uint32_t g_msTicks;

uint8_t MPU6050_StepDetect(int16_t ax, int16_t ay, int16_t az)
{
    int32_t dx, dy, dz;
    uint32_t diff;
    uint8_t step = 0U;
    uint32_t now = g_msTicks;

    if (!s_hasPrev) {
        s_prevAx = ax; s_prevAy = ay; s_prevAz = az;
        s_hasPrev = 1U;
        return 0U;
    }

    dx = (int32_t)ax - s_prevAx;
    dy = (int32_t)ay - s_prevAy;
    dz = (int32_t)az - s_prevAz;
    diff = (uint32_t)(dx < 0 ? -dx : dx)
         + (uint32_t)(dy < 0 ? -dy : dy)
         + (uint32_t)(dz < 0 ? -dz : dz);

    s_prevAx = ax; s_prevAy = ay; s_prevAz = az;

    if (!s_moving) {
        if (diff > STEP_DIFF_TH) {
            s_moving = 1U;
            if ((uint32_t)(now - s_lastStepMs) >= STEP_MIN_INTERVAL_MS) {
                s_steps++;
                s_lastStepMs = now;
                step = 1U;
            }
        }
    } else {
        if (diff < STEP_QUIET_TH) {
            s_moving = 0U;             /* 恢复静止，为下一步做准备 */
        }
    }

    return step;
}

uint32_t MPU6050_GetSteps(void)
{
    return s_steps;
}

void MPU6050_ResetSteps(void)
{
    s_steps = 0U;
    s_moving = 0U;
    s_hasPrev = 0U;
    s_lastStepMs = g_msTicks;
}
