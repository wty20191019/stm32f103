#ifndef __MPU6500_H
#define __MPU6500_H

#include "stm32f10x.h"
#include <stdint.h>

/* 宏定义配置区 - 可根据需要修改 */

// MPU6500 I2C 从机地址 (AD0 引脚电平决定)
// 规格书 6.2节: AD0=0 -> 0x68, AD0=1 -> 0x69
#define MPU6500_ADDR            0x68    

// 陀螺仪满量程配置 (对应 FS_SEL)
// 规格书 3.1节: 0:±250°/s, 1:±500°/s, 2:±1000°/s, 3:±2000°/s
#define MPU6500_GYRO_FS_SEL     3       

// 加速度计满量程配置 (对应 AFS_SEL)
// 规格书 3.2节: 0:±2g, 1:±4g, 2:±8g, 3:±16g
#define MPU6500_ACCEL_FS_SEL    3       

// 数字低通滤波器配置 (DLPF_CFG)
// 规格书 3.1节/3.2节: 0~6 可选, 常用 2 (92Hz)
#define MPU6500_DLPF_CFG        2

// 采样率分频器 (SMPLRT_DIV)
// 规格书 4.6节: 内部采样率 1kHz / (1 + SMPLRT_DIV)
#define MPU6500_SMPLRT_DIV      0       // 1kHz / 1 = 1kHz

/* 数据结构体 */
typedef struct {
    float  accel_x;
    float  accel_y;
    float  accel_z;
    float  gyro_x;
    float  gyro_y;
    float  gyro_z;
    float  temperature;
} MPU6500_Data_t;

/* 函数声明 */
uint8_t MPU6500_Init(void);
uint8_t MPU6500_ReadAll(MPU6500_Data_t *data);

#endif /* __MPU6500_H */
