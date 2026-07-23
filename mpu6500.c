#include "mpu6500.h"
#include "include.h"
#include "systick_delay.h"

/* ========== 软件 I2C 引脚定义（PB6=SCL, PB7=SDA） ========== */
#define I2C_SCL_H  GPIO_SetBits(GPIOB, GPIO_Pin_6)
#define I2C_SCL_L  GPIO_ResetBits(GPIOB, GPIO_Pin_6)
#define I2C_SDA_H  GPIO_SetBits(GPIOB, GPIO_Pin_7)
#define I2C_SDA_L  GPIO_ResetBits(GPIOB, GPIO_Pin_7)
#define I2C_SDA_R  ((GPIOB->IDR & GPIO_Pin_7) != 0)

/* 私有函数声明 */
static void I2C_Soft_Init(void);
static void I2C_Delay(void);
static void I2C_Start(void);
static void I2C_Stop(void);
static uint8_t I2C_WaitAck(void);
static void I2C_SendByte(uint8_t dat);
static uint8_t I2C_RecvByte(void);
static void I2C_SendAck(uint8_t ack);
static uint8_t I2C_WriteReg(uint8_t dev_addr, uint8_t reg, uint8_t val);
static uint8_t I2C_ReadReg(uint8_t dev_addr, uint8_t reg, uint8_t *val);
static uint8_t I2C_ReadMulti(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint8_t len);

/* ========== 软件 I2C 底层函数 ========== */
static void I2C_Soft_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    I2C_SCL_H;
    I2C_SDA_H;
}

static void I2C_Delay(void)
{
//    volatile uint32_t i = 0; // 约 100kHz（可根据主频调整）
//    while (i--) ;
}

static void I2C_Start(void)
{
    I2C_SDA_H; I2C_SCL_H; I2C_Delay();
    I2C_SDA_L; I2C_Delay();
    I2C_SCL_L;
}

static void I2C_Stop(void)
{
    I2C_SDA_L; I2C_SCL_H; I2C_Delay();
    I2C_SDA_H; I2C_Delay();
}

static uint8_t I2C_WaitAck(void)
{
    // SDA 切换为输入
    GPIOB->CRL &= 0x0FFFFFFF;
    GPIOB->CRL |= 0x80000000; // PB7 浮空输入
    I2C_SCL_H; I2C_Delay();
    uint8_t ack = I2C_SDA_R ? 1 : 0;
    I2C_SCL_L;
    // 恢复 SDA 为输出
    GPIOB->CRL &= 0x0FFFFFFF;
    GPIOB->CRL |= 0x30000000; // PB7 推挽输出 50MHz
    return ack;
}

static void I2C_SendByte(uint8_t dat)
{
    for (uint8_t i = 0; i < 8; i++) {
        if (dat & 0x80) I2C_SDA_H;
        else I2C_SDA_L;
        I2C_SCL_H; I2C_Delay(); I2C_SCL_L;
        dat <<= 1;
    }
}

static uint8_t I2C_RecvByte(void)
{
    uint8_t dat = 0;
    GPIOB->CRL &= 0x0FFFFFFF;
    GPIOB->CRL |= 0x80000000; // PB7 输入
    for (uint8_t i = 0; i < 8; i++) {
        I2C_SCL_H; I2C_Delay();
        dat = (dat << 1) | (I2C_SDA_R ? 1 : 0);
        I2C_SCL_L; I2C_Delay();
    }
    GPIOB->CRL &= 0x0FFFFFFF;
    GPIOB->CRL |= 0x30000000; // 恢复输出
    return dat;
}

static void I2C_SendAck(uint8_t ack)
{
    if (ack) I2C_SDA_H;
    else I2C_SDA_L;
    I2C_SCL_H; I2C_Delay(); I2C_SCL_L;
}

/* ========== 对外 I2C 读写接口 ========== */
static uint8_t I2C_WriteReg(uint8_t dev_addr, uint8_t reg, uint8_t val)
{
    I2C_Start();
    I2C_SendByte(dev_addr << 1);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_SendByte(reg);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_SendByte(val);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_Stop();
    return 0;
}

static uint8_t I2C_ReadReg(uint8_t dev_addr, uint8_t reg, uint8_t *val)
{
    I2C_Start();
    I2C_SendByte(dev_addr << 1);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_SendByte(reg);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_Start(); // Repeated Start
    I2C_SendByte((dev_addr << 1) | 0x01);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    *val = I2C_RecvByte();
    I2C_SendAck(1); // NACK
    I2C_Stop();
    return 0;
}

static uint8_t I2C_ReadMulti(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (len == 0) return 0;
    I2C_Start();
    I2C_SendByte(dev_addr << 1);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_SendByte(reg);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    I2C_Start();
    I2C_SendByte((dev_addr << 1) | 0x01);
    if (I2C_WaitAck()) { I2C_Stop(); return 1; }
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = I2C_RecvByte();
        if (i == len - 1) I2C_SendAck(1); // 最后一字节 NACK
        else I2C_SendAck(0); // 其余 ACK
    }
    I2C_Stop();
    return 0;
}

/* ========== 辅助函数：释放 PB4/PB5（JTAG 冲突解决） ========== */
void SetB4B5Float(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

uint8_t MPU6500_Init(void)
{
    uint8_t id = 0;

    SetB4B5Float();
    systick_delay_ms(20);

    I2C_Soft_Init();
    systick_delay_ms(10);

    // 检查设备ID
    if (I2C_ReadReg(MPU6500_ADDR, 0x75, &id)) return 1;
    if (id != 0x70 && id != 0x71) return 1;

    // 复位设备
    I2C_WriteReg(MPU6500_ADDR, 0x6B, 0x80);
    systick_delay_ms(100);

    // 唤醒并选择时钟源 (自动选择PLL)
    I2C_WriteReg(MPU6500_ADDR, 0x6B, 0x01);
    systick_delay_ms(10);

    // --- 陀螺仪配置 ---
    // GYRO_CONFIG: [7:5]自检, [4:3]FS_SEL, [2]保留, [1:0]FCHOICE_B
    uint8_t gyro_config = (MPU6500_GYRO_FS_SEL << 3) | (MPU6500_GYRO_FCHOICE_B & 0x03);
    I2C_WriteReg(MPU6500_ADDR, 0x1B, gyro_config);

    // CONFIG: [7]保留, [6]FIFO_MODE, [5:3]EXT_SYNC, [2:0]DLPF_CFG
    I2C_WriteReg(MPU6500_ADDR, 0x1A, MPU6500_GYRO_DLPF_CFG & 0x07);

    // --- 加速度计配置 ---
    // ACCEL_CONFIG: [7:5]自检, [4:3]FS_SEL, [2:0]保留
    uint8_t accel_config = (MPU6500_ACCEL_FS_SEL << 3);
    I2C_WriteReg(MPU6500_ADDR, 0x1C, accel_config);

    // ACCEL_CONFIG_2: [7:4]保留, [3]ACCEL_FCHOICE_B, [2:0]A_DLPF_CFG
    uint8_t accel2_cfg = ((MPU6500_ACCEL_FCHOICE_B & 0x01) << 3) | (MPU6500_ACCEL_DLPF_CFG & 0x07);
    I2C_WriteReg(MPU6500_ADDR, 0x1D, accel2_cfg);

    // --- 采样率分频器 ---
    I2C_WriteReg(MPU6500_ADDR, 0x19, MPU6500_SMPLRT_DIV);

    // 确认不处于休眠
    I2C_WriteReg(MPU6500_ADDR, 0x6B, 0x01);

    return 0;
}

/* ========== 读取所有传感器数据 ========== */
uint8_t MPU6500_ReadAll(MPU_Data_t *data)
{
    uint8_t buf[14];

    if (I2C_ReadMulti(MPU6500_ADDR, 0x3B, buf, 14))
        return 1;

    data->accel_x     = (int16_t)((buf[0] << 8) | buf[1]);
    data->accel_y     = (int16_t)((buf[2] << 8) | buf[3]);
    data->accel_z     = (int16_t)((buf[4] << 8) | buf[5]);
    data->temperature = (int16_t)((buf[6] << 8) | buf[7]);
    data->gyro_x      = (int16_t)((buf[8] << 8) | buf[9]);
    data->gyro_y      = (int16_t)((buf[10] << 8) | buf[11]);
    data->gyro_z      = (int16_t)((buf[12] << 8) | buf[13]);

    return 0;
}

