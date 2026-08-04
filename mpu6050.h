#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

/* ====================== 用户可配置宏 ====================== */

#define MPU6050_I2C             I2C1

/**
 * @brief AD0 引脚电平 (决定 I2C 地址)
 *        0: AD0接GND (地址 0x68)
 *        1: AD0接VCC (地址 0x69)
 */
#define MPU6050_AD0             0

/**
 * @brief 陀螺仪满量程 (°/s)
 *        可选: 250, 500, 1000, 2000
 */
#define MPU6050_GYRO_FS         2000

/**
 * @brief 加速度计满量程 (g)
 *        可选: 2, 4, 8, 16
 */
#define MPU6050_ACCEL_FS        16

/**
 * @brief 采样率分频系数
 *        输出采样率 = 内部采样率(1kHz) / (1 + SMPLRT_DIV)
 *        取值范围: 0~255
 *        例: 0 → 1kHz, 1 → 500Hz, 3 → 250Hz ...
 */
#define MPU6050_SMPLRT_DIV      0

/**
 * @brief 数字低通滤波器 (DLPF) 配置
 *        0: 260Hz   (陀螺仪延时 0ms)
 *        1: 184Hz   (陀螺仪延时 2.0ms)
 *        2: 94Hz    (陀螺仪延时 3.0ms)
 *        3: 44Hz    (陀螺仪延时 4.9ms)
 *        4: 21Hz    (陀螺仪延时 8.5ms)
 *        5: 10Hz    (陀螺仪延时 13.8ms)
 *        6: 5Hz     (陀螺仪延时 19.0ms)
 *        注: 该值同时影响加速度计和陀螺仪的滤波
 */
#define MPU6050_DLPF_CFG        2

/**
 * @brief 电源管理: 时钟源选择
 *        0: 内部8MHz振荡器
 *        1: PLL with X axis gyroscope reference (推荐)
 *        2: PLL with Y axis gyroscope reference
 *        3: PLL with Z axis gyroscope reference
 *        4: PLL with external 32.768kHz reference
 *        5: PLL with external 19.2MHz reference
 *        6: Reserved
 *        7: Stop (保持复位)
 *        通常设为 1 (PLL with X gyro) 以获得最佳性能
 */
#define MPU6050_CLOCK_SEL       1

/* ============================================================ */

/* 根据 AD0 自动计算 I2C 地址 */
#if MPU6050_AD0 == 0
#define MPU6050_ADDR_WRITE  0xD0
#define MPU6050_ADDR_READ   0xD1
#elif MPU6050_AD0 == 1
#define MPU6050_ADDR_WRITE  0xD2
#define MPU6050_ADDR_READ   0xD3
#else
#error "MPU6050_AD0 must be 0 or 1"
#endif

/* MPU6050 数据结构体 */
typedef struct {
    float temperature; /* 温度，单位 °C */
    float accel_x; /* X轴加速度，单位 g */
    float accel_y; /* Y轴加速度，单位 g */
    float accel_z; /* Z轴加速度，单位 g */
    float gyro_x; /* X轴角速度，单位 °/s */
    float gyro_y; /* Y轴角速度，单位 °/s */
    float gyro_z; /* Z轴角速度，单位 °/s */
} MPU_Data_t;
    



/* 初始化 I2C 和 MPU6050 */
void MPU_Init(void);

/* 读取一次完整数据 */
void MPU_ReadAll(MPU_Data_t *data);

#endif /* __MPU6050_H */