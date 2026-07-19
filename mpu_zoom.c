#include "mpu_zoom.h"


#define MPU6500_ACC_LSB_PER_G     2048.0f
#define MPU6500_GYRO_LSB_PER_DPS  16.4f
#define MPU6500_TEMP_LSB_PER_DEG  333.87f


void MPU6500_ConvertToPhysical(const MPU6500_Data_t *raw, MPU6500_Data_t *phy)
{
    // 加速度：phy = raw / LSB_per_g
    phy->accel_x = raw->accel_x / MPU6500_ACC_LSB_PER_G;
    phy->accel_y = raw->accel_y / MPU6500_ACC_LSB_PER_G;
    phy->accel_z = raw->accel_z / MPU6500_ACC_LSB_PER_G;

    // 陀螺仪：phy = raw / LSB_per_dps
    phy->gyro_x = raw->gyro_x / MPU6500_GYRO_LSB_PER_DPS;
    phy->gyro_y = raw->gyro_y / MPU6500_GYRO_LSB_PER_DPS;
    phy->gyro_z = raw->gyro_z / MPU6500_GYRO_LSB_PER_DPS;

    // 温度：phy = raw / LSB_per_degC + 21
    phy->temperature = raw->temperature / MPU6500_TEMP_LSB_PER_DEG + 21.0f;
}