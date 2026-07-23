#ifndef __MPU_ZOOM_H
#define __MPU_ZOOM_H
#include "mpu6500.h"


void MPU6500_ConvertToPhysical(const MPU_Data_t *raw, MPU_Data_t *phy);

#endif

