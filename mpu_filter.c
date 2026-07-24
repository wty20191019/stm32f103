#include "mpu_filter.h"
#include <IMU_FilterPortable.h>

void MPU_Filter_Init(MPU_FilterGroup *filter,
    float sample_hz,
    float acc_cutoff_hz,
    float gyro_cutoff_hz,
    uint16_t warmup_limit)
{
    for (int i = 0; i < 3; i++)
    {
        // 初始化加速度轴
        IMU_FilterPortable_Init(&filter->accel_state[i], warmup_limit);
        IMU_FilterPortable_DesignLP2(sample_hz, acc_cutoff_hz, &filter->accel_coeff[i]);

        // 初始化角速度轴
        IMU_FilterPortable_Init(&filter->gyro_state[i], warmup_limit);
        IMU_FilterPortable_DesignLP2(sample_hz, gyro_cutoff_hz, &filter->gyro_coeff[i]);
    }
}

void MPU_Filter_ProcessEx(const MPU_Data_t *input,
    MPU_Data_t *output,
    MPU_FilterGroup *filter)
{
    // 对每个轴分别滤波，结果写入 output
    output->accel_x = IMU_FilterPortable_Process(input->accel_x,
        &filter->accel_state[0],
        &filter->accel_coeff[0]);
    output->accel_y = IMU_FilterPortable_Process(input->accel_y,
        &filter->accel_state[1],
        &filter->accel_coeff[1]);
    output->accel_z = IMU_FilterPortable_Process(input->accel_z,
        &filter->accel_state[2],
        &filter->accel_coeff[2]);

    output->gyro_x = IMU_FilterPortable_Process(input->gyro_x,
        &filter->gyro_state[0],
        &filter->gyro_coeff[0]);
    output->gyro_y = IMU_FilterPortable_Process(input->gyro_y,
        &filter->gyro_state[1],
        &filter->gyro_coeff[1]);
    output->gyro_z = IMU_FilterPortable_Process(input->gyro_z,
        &filter->gyro_state[2],
        &filter->gyro_coeff[2]);

    // 温度一般不滤波，直接传递
    output->temperature = input->temperature;
}