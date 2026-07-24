#ifndef __MPU6500_H
#define __MPU6500_H

#include "stm32f10x.h"
#include <stdint.h>

// ==================== 用户配置区 ====================

// MPU6500 I2C 地址 (AD0=0:0x68, AD0=1:0x69)
#define MPU6500_ADDR            0x68

// ---------- 陀螺仪配置 ----------
// 满量程: 0->±250°/s, 1->±500°/s, 2->±1000°/s, 3->±2000°/s
#define MPU6500_GYRO_FS_SEL     3

// DLPF 旁路控制: 0=启用DLPF, 1=旁路(带宽3600Hz, 8kHz输出), 2=旁路(带宽8800Hz, 32kHz输出)
#define MPU6500_GYRO_FCHOICE_B  0   // 0:启用DLPF

// DLPF 带宽档位 (仅在 FCHOICE_B=0 时有效)
// 0:250Hz/8kHz, 1:184Hz/1kHz, 2:92Hz/1kHz, 3:41Hz/1kHz,
// 4:20Hz/1kHz, 5:10Hz/1kHz, 6:5Hz/1kHz, 7:3600Hz/8kHz
#define MPU6500_GYRO_DLPF_CFG   2   // 92Hz, 1kHz内部采样

// ---------- 加速度计配置 ----------
// 满量程: 0->±2g, 1->±4g, 2->±8g, 3->±16g
#define MPU6500_ACCEL_FS_SEL    3

// DLPF 旁路控制: 0=启用DLPF, 1=旁路(带宽1.13kHz, 4kHz输出)
#define MPU6500_ACCEL_FCHOICE_B 0   // 0:启用DLPF

// DLPF 带宽档位 (仅在 FCHOICE_B=0 时有效)
// 0:460Hz/1kHz, 1:184Hz/1kHz, 2:92Hz/1kHz, ..., 6:5Hz/1kHz, 7:460Hz/1kHz
#define MPU6500_ACCEL_DLPF_CFG  2   // 92Hz, 1kHz内部采样

// ---------- 采样率分频 ----------
// 最终输出速率 = 内部采样率 / (1 + SMPLRT_DIV)
// 当 DLPF_CFG=1~6 时内部采样率为1kHz; DLPF_CFG=0或7时为8kHz
// 这里设为4，得到 1000/(0+1)=1000Hz (前提是内部采样率1kHz)
#define MPU6500_SMPLRT_DIV      0   // 输出1000Hz

/* 数据结构体 */
typedef struct {
    float  accel_x;
    float  accel_y;
    float  accel_z;
    float  gyro_x;
    float  gyro_y;
    float  gyro_z;
    float  temperature;
} MPU_Data_t;

/* 函数声明 */
uint8_t MPU6500_Init(void);
uint8_t MPU6500_ReadAll(MPU_Data_t *data);
#endif /* __MPU6500_H */
