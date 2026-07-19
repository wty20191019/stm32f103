#ifndef __ATTITUDE_6AXIS_H
#define __ATTITUDE_6AXIS_H

#include <stdint.h>
#include "mpu6500.h"   // 包含 MPU6500_Data_t 定义

typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
    float exInt;
    float eyInt;
    float ezInt;
    float kp;
    float ki;
    float pitchDeg;
    float rollDeg;
    float yawDeg;
} Attitude6AxisState;

void Attitude6Axis_Init(Attitude6AxisState *state, float kp, float ki);
void Attitude6Axis_Reset(Attitude6AxisState *state);

/* 新接口：直接使用 MPU6500_Data_t（物理单位：g, °/s） */
// 6轴姿态更新函数
void Attitude6Axis_Update(Attitude6AxisState *state,
    const MPU6500_Data_t *data,
    float dtSec);



#endif /* __ATTITUDE_6AXIS_H */
