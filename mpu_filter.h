#ifndef __MPU6500_FILTER_H
#define __MPU6500_FILTER_H

#include "IMU_FilterPortable.h"    // 滤波器头文件
#include "mpu6500.h"               // MPU6500_Data_t 结构体

/* 滤波器组：为加速度三轴和角速度三轴各分配一个独立的二阶低通滤波器 */
typedef struct {
    IMU_FilterPortableBiquadState accel_state[3]; // 加速度 X/Y/Z 状态
    IMU_FilterPortableBiquadCoeff accel_coeff[3]; // 加速度 X/Y/Z 系数
    IMU_FilterPortableBiquadState gyro_state[3]; // 角速度 X/Y/Z 状态
    IMU_FilterPortableBiquadCoeff gyro_coeff[3]; // 角速度 X/Y/Z 系数
} MPU_FilterGroup;

/*
 * 初始化所有滤波器
 * @param filter      : 滤波器组指针
 * @param sample_hz   : 采样频率 (Hz)，例如 100.0f
 * @param acc_cutoff_hz   : 加速度截止频率 (Hz)，例如 20.0f
 * @param gyro_cutoff_hz   : 角速度截止频率 (Hz)，例如 30.0f
 * @param warmup_limit: 预热次数，滤波开始前直接输出原始值的次数
 */
void MPU_Filter_Init(MPU_FilterGroup *filter,
    float sample_hz,
    float acc_cutoff_hz,
    float gyro_cutoff_hz,
    uint16_t warmup_limit);

/*
 * 对一帧 MPU6500 数据进行滤波处理
 * @param input  : 原始数据指针
 * @param output : 滤波后数据指针（可与 input 相同实现原地滤波）
 * @param filter : 滤波器组指针
 */
void MPU_Filter_ProcessEx(const MPU_Data_t *input,
    MPU_Data_t *output,
    MPU_FilterGroup *filter);

#endif /* __MPU6500_FILTER_H */