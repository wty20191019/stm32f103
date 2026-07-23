#ifndef __ALL_DATA_H__  
#define __ALL_DATA_H__ 

#include "mpu6500.h"
#include <mpu_filter.h>
#include <imu_bias_calib.h>
#include <attitude6axis.h>

typedef struct
{
    MPU_Data_t mpu_data0; // 原始数据

    MPU_Data_t Zoom_mpu_data0; // 缩放后的数据

    MPU_FilterGroup mpu_filter; // 滤波器组实例
    MPU_Data_t RF_Zoom_mpu_data0; // 滤波后数据

    IMU_BiasCalibState imu_bias_calib; // IMU 偏置校准与跟踪状态
    MPU_Data_t BT_RF_Zoom_mpu_data0; // 偏置补偿后数据

    Attitude6AxisState attState; // 姿态解算状态
    
}mpu_All_Data;

extern mpu_All_Data mpu_all_data;

#endif 
