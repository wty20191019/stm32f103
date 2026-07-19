#include "imu_bias_calib.h"

/* 校准/跟踪参数 */
#define CALIB_SAMPLE_NUM        200     /* 校准采样数 */
#define GYRO_TRACK_THRES_DPS    0.5f    /* 静止判定阈值 (帧间角速度变化，单位 °/s) */
#define GYRO_TRACK_THRES_SQ     (GYRO_TRACK_THRES_DPS * GYRO_TRACK_THRES_DPS)
#define TRACK_ALPHA             0.002f  /* 陀螺零偏跟踪低通系数 */

void IMU_BiasCalib_Init(IMU_BiasCalibState *state)
{
    for (int i = 0; i < 3; i++) {
        state->gyro_bias[i] = 0.0f;
        state->accel_bias[i] = 0.0f;
        state->calib_acc_sum[i] = 0.0f;
        state->calib_gyro_sum[i] = 0.0f;
    }

    state->calib_sample_cnt = 0;
    state->calib_phase = 0;

    state->prev_input.accel_x = 0.0f;
    state->prev_input.accel_y = 0.0f;
    state->prev_input.accel_z = 0.0f;
    state->prev_input.gyro_x = 0.0f;
    state->prev_input.gyro_y = 0.0f;
    state->prev_input.gyro_z = 0.0f;
    state->prev_input.temperature = 0.0f;
}

uint8_t IMU_BiasCalib_IsDone(const IMU_BiasCalibState *state)
{
    return state->calib_phase;
}

void IMU_BiasCalib_Update(IMU_BiasCalibState *state,
    const MPU6500_Data_t *input,
    MPU6500_Data_t *output)
{
    if (state->calib_phase == 0) {
        /* ---------- 陀螺仪偏置校准 + 加速度计偏置校准 ---------- */
        state->calib_acc_sum[0] += input->accel_x;
        state->calib_acc_sum[1] += input->accel_y;
        state->calib_acc_sum[2] += input->accel_z;
        state->calib_gyro_sum[0] += input->gyro_x;
        state->calib_gyro_sum[1] += input->gyro_y;
        state->calib_gyro_sum[2] += input->gyro_z;
        state->calib_sample_cnt++;

        if (state->calib_sample_cnt >= CALIB_SAMPLE_NUM) {
            const float inv_n = 1.0f / (float)CALIB_SAMPLE_NUM;

            /* 加速度计零偏：假设校准期间静止且Z轴朝上，Z向扣除1g重力 */
            state->accel_bias[0] = state->calib_acc_sum[0] * inv_n;
            state->accel_bias[1] = state->calib_acc_sum[1] * inv_n;
            state->accel_bias[2] = state->calib_acc_sum[2] * inv_n - 1.0f;

            /* 陀螺仪零偏：静止时三轴角速度均值即为零偏 */
            state->gyro_bias[0] = state->calib_gyro_sum[0] * inv_n;
            state->gyro_bias[1] = state->calib_gyro_sum[1] * inv_n;
            state->gyro_bias[2] = state->calib_gyro_sum[2] * inv_n;

            /* 将当前帧作为跟踪起点 */
            state->prev_input = *input;
            state->calib_phase = 1;
        }
    }
    else {
        /* ---------- 陀螺仪偏置跟踪 ---------- */
        float dx = input->gyro_x - state->prev_input.gyro_x;
        float dy = input->gyro_y - state->prev_input.gyro_y;
        float dz = input->gyro_z - state->prev_input.gyro_z;
        float delta_sq = dx * dx + dy * dy + dz * dz;

        /* 当帧间角速度变化很小时，认为设备近似静止，低通跟踪零偏 */
        if (delta_sq < GYRO_TRACK_THRES_SQ) {
            state->gyro_bias[0] += TRACK_ALPHA * (input->gyro_x - state->gyro_bias[0]);
            state->gyro_bias[1] += TRACK_ALPHA * (input->gyro_y - state->gyro_bias[1]);
            state->gyro_bias[2] += TRACK_ALPHA * (input->gyro_z - state->gyro_bias[2]);
        }
    }

    /* 保存当前输入，用于下一帧跟踪 */
    state->prev_input = *input;

    /* 应用偏置补偿 */
    output->temperature = input->temperature;
    output->accel_x = input->accel_x - state->accel_bias[0];
    output->accel_y = input->accel_y - state->accel_bias[1];
    output->accel_z = input->accel_z - state->accel_bias[2];
    output->gyro_x  = input->gyro_x  - state->gyro_bias[0];
    output->gyro_y  = input->gyro_y  - state->gyro_bias[1];
    output->gyro_z  = input->gyro_z  - state->gyro_bias[2];
}