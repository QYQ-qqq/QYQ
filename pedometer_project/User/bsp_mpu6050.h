#ifndef __BSP_MPU6050_H
#define __BSP_MPU6050_H

#include "stm32f10x.h"

/* 模拟 IIC 引脚：SCL=PB6, SDA=PB7（硬件 IIC1 被占用，此处纯软件模拟） */
#define MPU_IIC_PORT        GPIOB
#define MPU_IIC_SCL_PIN     GPIO_Pin_6
#define MPU_IIC_SDA_PIN     GPIO_Pin_7

/* MPU6050 设备地址（AD0 接低电平 = 0xD0/0xD1；若 AD0 接高改为 0xD2/0xD3） */
#define MPU6050_ADDR_WRITE  0xD0U
#define MPU6050_ADDR_READ   0xD1U

/* 加速度量程 ±2g，灵敏度 16384 LSB/g */
#define MPU_ACCEL_SENS      16384.0f

/* 寄存器地址 */
#define MPU_REG_SMPLRT_DIV  0x19U
#define MPU_REG_CONFIG      0x1AU
#define MPU_REG_GYRO_CONFIG 0x1BU
#define MPU_REG_ACCEL_CONFIG 0x1CU
#define MPU_REG_PWR_MGMT_1  0x6BU
#define MPU_REG_WHO_AM_I    0x75U
#define MPU_REG_ACCEL_XOUT_H 0x3BU

/**
 * @brief 初始化模拟 IIC 和 MPU6050
 * @retval 0=成功（读到正确的 WHO_AM_I），非0=失败（未检测到器件）
 */
uint8_t MPU6050_Init(void);

/**
 * @brief 读取三轴加速度原始值
 * @param ax,ay,az 输出：原始 ADC 值（int16）
 */
void MPU6050_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az);

/**
 * @brief 晃动计步：每 10~20ms 调用一次，内部用差分+滞回状态机判断一步
 * @param ax,ay,az 本次三轴加速度原始值
 * @retval 本调用是否新增一步（1=计了一步）
 */
uint8_t MPU6050_StepDetect(int16_t ax, int16_t ay, int16_t az);

/** @brief 获取当前累计步数 */
uint32_t MPU6050_GetSteps(void);

/** @brief 清零步数 */
void MPU6050_ResetSteps(void);

#endif
