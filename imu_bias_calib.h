#ifndef __IMU_BIAS_CALIB_H
#define __IMU_BIAS_CALIB_H

#include "mpu6500.h"       // 包含 MPU6500_Data_t
#include <stdint.h>

/* IMU 偏置校准与跟踪状态 */
typedef struct {
    float gyro_bias[3]; /* 陀螺仪零偏，单位 °/s */
    float accel_bias[3]; /* 加速度计零偏，单位 g  */

    float calib_acc_sum[3]; /* 校准期间加速度累计 */
    float calib_gyro_sum[3]; /* 校准期间陀螺仪累计 */
    uint16_t calib_sample_cnt;

    MPU6500_Data_t prev_input; /* 上一帧输入，用于静止检测 */
    uint8_t calib_phase; /* 0: 正在校准, 1: 校准完成并跟踪 */
} IMU_BiasCalibState;

/* 初始化校准状态 */
void IMU_BiasCalib_Init(IMU_BiasCalibState *state);

/*
 * 更新偏置校准/跟踪，并输出补偿后的数据
 * @param state  : 校准状态
 * @param input  : 输入的滤波后 MPU6500 数据（浮点物理单位）
 * @param output : 输出的偏置补偿后数据（可与 input 同址）
 */
void IMU_BiasCalib_Update(IMU_BiasCalibState *state,
    const MPU6500_Data_t *input,
    MPU6500_Data_t *output);

/* 获取校准是否完成 */
uint8_t IMU_BiasCalib_IsDone(const IMU_BiasCalibState *state);

#endif /* __IMU_BIAS_CALIB_H */