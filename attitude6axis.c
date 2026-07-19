#include "attitude6axis.h"
#include <math.h>

#define ATT6_DEG2RAD (0.01745329251994329577f)  // PI / 180.0f
#define ATT6_RAD2DEG (57.295779513082320876f)   // 180.0f / PI

static float att6InvSqrt(float x)
{
    if (x <= 0.0f)
        return 0.0f;
    return 1.0f / sqrtf(x);
}

static float att6Clamp(float value, float minValue, float maxValue)
{
    if (value < minValue) return minValue;
    if (value > maxValue) return maxValue;
    return value;
}

void Attitude6Axis_Reset(Attitude6AxisState *state)
{
    if (state == 0) return;
    state->q0 = 1.0f;
    state->q1 = 0.0f;
    state->q2 = 0.0f;
    state->q3 = 0.0f;
    state->exInt = 0.0f;
    state->eyInt = 0.0f;
    state->ezInt = 0.0f;
    state->pitchDeg = 0.0f;
    state->rollDeg = 0.0f;
    state->yawDeg = 0.0f;
}

void Attitude6Axis_Init(Attitude6AxisState *state, float kp, float ki)
{
    if (state == 0) return;
    Attitude6Axis_Reset(state);
    state->kp = kp;
    state->ki = ki;
}

// 6轴姿态更新函数
void Attitude6Axis_Update(Attitude6AxisState *state,
    const MPU6500_Data_t *data,
    float dtSec)
{
    float q0, q1, q2, q3;
    float norm;
    float ex, ey, ez;
    float vx, vy, vz;
    float gxRad, gyRad, gzRad;
    float q0Last, q1Last, q2Last, q3Last;
    float halfT;
    float sinp;

    if (state == 0 || data == 0) return;
    if (dtSec <= 0.0f) return;

    q0 = state->q0;
    q1 = state->q1;
    q2 = state->q2;
    q3 = state->q3;

    // 陀螺仪：度/秒 → 弧度/秒
    gxRad = data->gyro_x * ATT6_DEG2RAD;
    gyRad = data->gyro_y * ATT6_DEG2RAD;
    gzRad = data->gyro_z * ATT6_DEG2RAD;

    // 加速度归一化（输入已经是 g 单位）
    norm = att6InvSqrt(data->accel_x * data->accel_x +
                       data->accel_y * data->accel_y +
                       data->accel_z * data->accel_z);

    if (norm > 0.0f)
    {
        float axN = data->accel_x * norm;
        float ayN = data->accel_y * norm;
        float azN = data->accel_z * norm;

        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        ex = ayN * vz - azN * vy;
        ey = azN * vx - axN * vz;
        ez = axN * vy - ayN * vx;

        state->exInt += state->ki * ex * dtSec;
        state->eyInt += state->ki * ey * dtSec;
        state->ezInt += state->ki * ez * dtSec;

        gxRad += state->kp * ex + state->exInt;
        gyRad += state->kp * ey + state->eyInt;
        gzRad += state->kp * ez + state->ezInt;
    }

    halfT = 0.5f * dtSec;
    q0Last = q0; q1Last = q1; q2Last = q2; q3Last = q3;

    q0 += (-q1Last * gxRad - q2Last * gyRad - q3Last * gzRad) * halfT;
    q1 += (q0Last * gxRad + q2Last * gzRad - q3Last * gyRad) * halfT;
    q2 += (q0Last * gyRad - q1Last * gzRad + q3Last * gxRad) * halfT;
    q3 += (q0Last * gzRad + q1Last * gyRad - q2Last * gxRad) * halfT;

    norm = att6InvSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (norm > 0.0f)
    {
        q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;
    }

    state->q0 = q0; state->q1 = q1; state->q2 = q2; state->q3 = q3;

    // 计算原始的 roll 和 pitch（标准 ZYX 顺序）
    float rollCalc  = atan2f(2.0f*(q0*q1 + q2*q3),
        1.0f - 2.0f*(q1*q1 + q2*q2)) * ATT6_RAD2DEG;
    sinp = 2.0f*(q0*q2 - q3*q1);
    sinp = att6Clamp(sinp, -1.0f, 1.0f);
    float pitchCalc = asinf(sinp) * ATT6_RAD2DEG;

    // 对调 pitch 和 roll
    state->pitchDeg = rollCalc;
    state->rollDeg  = pitchCalc;

    state->yawDeg   = atan2f(2.0f*(q0*q3 + q1*q2),
        1.0f - 2.0f*(q2*q2 + q3*q3)) * ATT6_RAD2DEG;
}