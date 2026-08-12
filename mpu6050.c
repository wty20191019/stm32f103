#include "mpu6050.h"
#include <include.h>
#include <tim1_scheduler.h>
#include <systick_delay.h>

/* 寄存器地址 */
#define SMPLRT_DIV       0x19
#define CONFIG           0x1A
#define GYRO_CONFIG      0x1B
#define ACCEL_CONFIG     0x1C
#define PWR_MGMT_1       0x6B
#define ACCEL_XOUT_H     0x3B

/* ---------- 根据宏定义生成寄存器值和缩放因子 ---------- */

/* 陀螺仪配置 */
#if MPU6050_GYRO_FS == 250
#define GYRO_CONFIG_VAL     0x00
#define GYRO_SCALE          131.0f
#elif MPU6050_GYRO_FS == 500
#define GYRO_CONFIG_VAL     0x08
#define GYRO_SCALE          65.5f
#elif MPU6050_GYRO_FS == 1000
#define GYRO_CONFIG_VAL     0x10
#define GYRO_SCALE          32.8f
#elif MPU6050_GYRO_FS == 2000
#define GYRO_CONFIG_VAL     0x18
#define GYRO_SCALE          16.4f
#else
#error "Invalid MPU6050_GYRO_FS value (choose 250/500/1000/2000)"
#endif

/* 加速度计配置 */
#if MPU6050_ACCEL_FS == 2
#define ACCEL_CONFIG_VAL    0x00
#define ACCEL_SCALE         16384.0f
#elif MPU6050_ACCEL_FS == 4
#define ACCEL_CONFIG_VAL    0x08
#define ACCEL_SCALE         8192.0f
#elif MPU6050_ACCEL_FS == 8
#define ACCEL_CONFIG_VAL    0x10
#define ACCEL_SCALE         4096.0f
#elif MPU6050_ACCEL_FS == 16
#define ACCEL_CONFIG_VAL    0x18
#define ACCEL_SCALE         2048.0f
#else
#error "Invalid MPU6050_ACCEL_FS value (choose 2/4/8/16)"
#endif

/* ---------- 软件 I2C 引脚定义 ---------- */

/* SCL -> PB6, SDA -> PB7 (与硬件 I2C 同引脚，但用 GPIO 模拟) */
#define I2C_SCL_PORT    GPIOB
#define I2C_SCL_PIN     GPIO_Pin_6
#define I2C_SDA_PORT    GPIOB
#define I2C_SDA_PIN     GPIO_Pin_7

#define I2C_SCL_H()     GPIO_SetBits(I2C_SCL_PORT, I2C_SCL_PIN)
#define I2C_SCL_L()     GPIO_ResetBits(I2C_SCL_PORT, I2C_SCL_PIN)
#define I2C_SDA_H()     GPIO_SetBits(I2C_SDA_PORT, I2C_SDA_PIN)
#define I2C_SDA_L()     GPIO_ResetBits(I2C_SDA_PORT, I2C_SDA_PIN)
#define I2C_SCL_READ()  GPIO_ReadInputDataBit(I2C_SCL_PORT, I2C_SCL_PIN)
#define I2C_SDA_READ()  GPIO_ReadInputDataBit(I2C_SDA_PORT, I2C_SDA_PIN)

/* I2C 延时：控制通信速度，约 100kHz */
#define I2C_DELAY_US    5

static void I2C_Delay(void)
{
    //systick_delay_us(I2C_DELAY_US);
}

/* ---------- 软件 I2C 底层操作 ---------- */

/**
 * @brief SDA 设置为输入模式（开漏输出+上拉，释放总线）
 */
static void SDA_Input(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; /* 上拉输入 */
    GPIO_Init(I2C_SDA_PORT, &GPIO_InitStructure);
}

/**
 * @brief SDA 设置为输出模式（开漏输出）
 */
static void SDA_Output(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD; /* 开漏输出 */
    GPIO_Init(I2C_SDA_PORT, &GPIO_InitStructure);
}

/**
 * @brief 发送 START 条件：SCL=1 时，SDA 从高变低
 */
static void I2C_Start(void)
{
    SDA_Output();
    I2C_SDA_H();
    I2C_SCL_H();
    I2C_Delay();
    I2C_SDA_L();
    I2C_Delay();
    I2C_SCL_L();
    I2C_Delay();
}

/**
 * @brief 发送 STOP 条件：SCL=1 时，SDA 从低变高
 */
static void I2C_Stop(void)
{
    SDA_Output();
    I2C_SDA_L();
    I2C_Delay();
    I2C_SCL_H();
    I2C_Delay();
    I2C_SDA_H();
    I2C_Delay();
}

/**
 * @brief 发送一个字节，返回 ACK 状态
 * @return 0: ACK (从机应答), 1: NACK (从机无应答)
 */
static uint8_t I2C_SendByte(uint8_t byte)
{
    SDA_Output();
    for (uint8_t i = 0; i < 8; i++) {
        if (byte & 0x80) {
            I2C_SDA_H();
        }
        else {
            I2C_SDA_L();
        }
        byte <<= 1;
        I2C_Delay();
        I2C_SCL_H();
        I2C_Delay();
        I2C_SCL_L();
        I2C_Delay();
    }

    /* 释放 SDA，准备接收 ACK */
    SDA_Input();
    I2C_SDA_H(); /* 释放总线 */
    I2C_Delay();
    I2C_SCL_H();
    I2C_Delay();

    uint8_t ack = I2C_SDA_READ(); /* 0=ACK, 1=NACK */

    I2C_SCL_L();
    I2C_Delay();

    return ack;
}

/**
 * @brief 接收一个字节
 * @param ack 1: 发送 ACK (继续接收), 0: 发送 NACK (最后一字节)
 * @return 接收到的字节
 */
static uint8_t I2C_ReceiveByte(uint8_t ack)
{
    uint8_t byte = 0;

    SDA_Input();
    I2C_SDA_H(); /* 释放总线 */

    for (uint8_t i = 0; i < 8; i++) {
        byte <<= 1;
        I2C_SCL_H();
        I2C_Delay();
        if (I2C_SDA_READ()) {
            byte |= 0x01;
        }
        I2C_SCL_L();
        I2C_Delay();
    }

    /* 发送 ACK/NACK */
    SDA_Output();
    if (ack) {
        I2C_SDA_L(); /* ACK */
    }
    else {
        I2C_SDA_H(); /* NACK */
    }
    I2C_Delay();
    I2C_SCL_H();
    I2C_Delay();
    I2C_SCL_L();
    I2C_Delay();

    return byte;
}

/* ---------- 软件 I2C 读写接口 ---------- */

/**
 * @brief 向指定寄存器写入一个字节
 * @return 0: 成功, 1: 从机无应答
 */
static uint8_t I2C_WriteByte(uint8_t reg, uint8_t data)
{
    I2C_Start();

    if (I2C_SendByte(MPU6050_ADDR_WRITE)) {
        I2C_Stop();
        return 1;  /* 地址无应答 */
    }

    if (I2C_SendByte(reg)) {
        I2C_Stop();
        return 1;  /* 寄存器地址无应答 */
    }

    if (I2C_SendByte(data)) {
        I2C_Stop();
        return 1;  /* 数据无应答 */
    }

    I2C_Stop();
    return 0;
}

/**
 * @brief 从指定寄存器开始读取多个字节
 * @return 0: 成功, 1: 从机无应答
 */
static uint8_t I2C_ReadBytes(uint8_t startReg, uint8_t *buf, uint8_t len)
{
    /* 第一阶段：写寄存器地址 */
    I2C_Start();

    if (I2C_SendByte(MPU6050_ADDR_WRITE)) {
        I2C_Stop();
        return 1;
    }

    if (I2C_SendByte(startReg)) {
        I2C_Stop();
        return 1;
    }

    /* 第二阶段：重复 START，读取数据 */
    I2C_Start();

    if (I2C_SendByte(MPU6050_ADDR_READ)) {
        I2C_Stop();
        return 1;
    }

    for (uint8_t i = 0; i < len; i++) {
        /* 最后一个字节发 NACK，其余发 ACK */
        buf[i] = I2C_ReceiveByte(i < len - 1);
    }

    I2C_Stop();
    return 0;
}

/* ---------- 对外接口 ---------- */

void MPU_Init(void)
{
    systick_delay_ms(200);

    GPIO_InitTypeDef GPIO_InitStructure;

    /* 使能 GPIOB 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* SCL 配置为开漏输出 */
    GPIO_InitStructure.GPIO_Pin = I2C_SCL_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_Init(I2C_SCL_PORT, &GPIO_InitStructure);

    /* SDA 配置为上拉输入（初始释放总线） */
    GPIO_InitStructure.GPIO_Pin = I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(I2C_SDA_PORT, &GPIO_InitStructure);

    /* 初始状态：SCL=1, SDA=1 */
    I2C_SCL_H();
    I2C_SDA_H();

    systick_delay_ms(10);

    /* ---- 配置 MPU6050 ---- */
    /* 1. 唤醒并选择时钟源 */
    I2C_WriteByte(PWR_MGMT_1, MPU6050_CLOCK_SEL);
    systick_delay_ms(200);

    /* 2. 设置采样率分频 */
    I2C_WriteByte(SMPLRT_DIV, MPU6050_SMPLRT_DIV);

    /* 3. 设置 DLPF */
    I2C_WriteByte(CONFIG, MPU6050_DLPF_CFG);

    /* 4. 设置陀螺仪量程 */
    I2C_WriteByte(GYRO_CONFIG, GYRO_CONFIG_VAL);

    /* 5. 设置加速度计量程 */
    I2C_WriteByte(ACCEL_CONFIG, ACCEL_CONFIG_VAL);
}

void MPU_ReadAll(MPU_Data_t *data) {
    uint8_t raw[14];
    int16_t accel_raw[3], temp_raw, gyro_raw[3];

    I2C_ReadBytes(ACCEL_XOUT_H, raw, 14);

    accel_raw[0] = (int16_t)((raw[0] << 8) | raw[1]);
    accel_raw[1] = (int16_t)((raw[2] << 8) | raw[3]);
    accel_raw[2] = (int16_t)((raw[4] << 8) | raw[5]);
    temp_raw      = (int16_t)((raw[6] << 8) | raw[7]);
    gyro_raw[0]   = (int16_t)((raw[8] << 8) | raw[9]);
    gyro_raw[1]   = (int16_t)((raw[10] << 8) | raw[11]);
    gyro_raw[2]   = (int16_t)((raw[12] << 8) | raw[13]);

    /* 温度转换 */
    data->temperature = (float)temp_raw / 340.0f + 36.53f;

    /* 加速度转换（使用宏定义的缩放因子） */
    data->accel_x = (float)accel_raw[0] / ACCEL_SCALE;
    data->accel_y = (float)accel_raw[1] / ACCEL_SCALE;
    data->accel_z = (float)accel_raw[2] / ACCEL_SCALE;

    /* 角速度转换（使用宏定义的缩放因子） */
    data->gyro_x = (float)gyro_raw[0] / GYRO_SCALE;
    data->gyro_y = (float)gyro_raw[1] / GYRO_SCALE;
    data->gyro_z = (float)gyro_raw[2] / GYRO_SCALE;
}