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

/* DLPF 配置检查 */
#if MPU6050_DLPF_CFG > 6
#error "MPU6050_DLPF_CFG must be between 0 and 6"
#endif

/* 时钟源检查 */
#if MPU6050_CLOCK_SEL > 7
#error "MPU6050_CLOCK_SEL must be between 0 and 7"
#endif



/* ---------- I2C 底层操作（使用宏定义的 I2C 外设） ---------- */
static uint8_t I2C_WriteByte(uint8_t reg, uint8_t data) {
    while (I2C_GetFlagStatus(MPU6050_I2C, I2C_FLAG_BUSY)) ;
    I2C_GenerateSTART(MPU6050_I2C, ENABLE);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_MODE_SELECT)) ;

    I2C_Send7bitAddress(MPU6050_I2C, MPU6050_ADDR_WRITE, I2C_Direction_Transmitter);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) ;

    I2C_SendData(MPU6050_I2C, reg);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_BYTE_TRANSMITTING)) ;

    I2C_SendData(MPU6050_I2C, data);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_BYTE_TRANSMITTED)) ;

    I2C_GenerateSTOP(MPU6050_I2C, ENABLE);
    return 0;
}

static uint8_t I2C_ReadBytes(uint8_t startReg, uint8_t *buf, uint8_t len) {
    while (I2C_GetFlagStatus(MPU6050_I2C, I2C_FLAG_BUSY)) ;
    I2C_GenerateSTART(MPU6050_I2C, ENABLE);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_MODE_SELECT)) ;

    I2C_Send7bitAddress(MPU6050_I2C, MPU6050_ADDR_WRITE, I2C_Direction_Transmitter);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) ;

    I2C_SendData(MPU6050_I2C, startReg);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_BYTE_TRANSMITTED)) ;

    I2C_GenerateSTART(MPU6050_I2C, ENABLE);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_MODE_SELECT)) ;

    I2C_Send7bitAddress(MPU6050_I2C, MPU6050_ADDR_WRITE, I2C_Direction_Receiver);
    while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED)) ;

    for (uint8_t i = 0; i < len; i++) {
        if (i == len - 1) {
            I2C_AcknowledgeConfig(MPU6050_I2C, DISABLE);
        }
        while (!I2C_CheckEvent(MPU6050_I2C, I2C_EVENT_MASTER_BYTE_RECEIVED)) ;
        buf[i] = I2C_ReceiveData(MPU6050_I2C);
    }

    I2C_GenerateSTOP(MPU6050_I2C, ENABLE);
    I2C_AcknowledgeConfig(MPU6050_I2C, ENABLE);
    return 0;
}

/* ---------- 对外接口 ---------- */

void MPU_Init(void)
{
    systick_delay_ms(200);
    GPIO_InitTypeDef GPIO_InitStructure;
    I2C_InitTypeDef I2C_InitStructure;

    /* 使能 I2C1 时钟 (APB1) 和 GPIOB 时钟 (APB2) */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PB6(SCL), PB7(SDA) 复用开漏输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* I2C 配置 */
    I2C_DeInit(MPU6050_I2C);
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = 0x00;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_InitStructure.I2C_ClockSpeed = 400000;
    I2C_Init(MPU6050_I2C, &I2C_InitStructure);

    I2C_Cmd(MPU6050_I2C, ENABLE);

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