#ifndef FLASH_PID_H
#define FLASH_PID_H


#include "pid.h"
#include <all_control.h>

/* Flash 存储地址（根据实际芯片调整）*/
// STM32F103C6 (32KB Flash)：最后 1KB 页起始地址 0x08007C00
// STM32F103C8 (64KB Flash)：最后 1KB 页起始地址 0x0800FC00
#define PID_FLASH_ADDR_START    0x08007C00
#define PID_FLASH_SIZE          sizeof(All_PID_Controler)

/* 滑块 ID 枚举 */
typedef enum {
    SLIDER_PITCH_ANGLE_KP = 1, // 原0 -> 1
    SLIDER_PITCH_ANGLE_KI, // 2
    SLIDER_PITCH_ANGLE_KD, // 3
    SLIDER_PITCH_GYRO_KP, // 4
    SLIDER_PITCH_GYRO_KI, // 5
    SLIDER_PITCH_GYRO_KD, // 6
    SLIDER_ROLL_ANGLE_KP, // 7
    SLIDER_ROLL_ANGLE_KI, // 8
    SLIDER_ROLL_ANGLE_KD,// 9
    SLIDER_ROLL_GYRO_KP, // 10
    SLIDER_ROLL_GYRO_KI, // 11
    SLIDER_ROLL_GYRO_KD, // 12
    SLIDER_YAW_ANGLE_KP,// 13
    SLIDER_YAW_ANGLE_KI,// 14
    SLIDER_YAW_ANGLE_KD, // 15
    SLIDER_YAW_GYRO_KP, // 16
    SLIDER_YAW_GYRO_KI, // 17
    SLIDER_YAW_GYRO_KD, // 18
    SLIDER_COUNT                 // 19（用于范围检查）
} SliderId_t;

/* 函数声明 */
void Flash_Init(void);
void Flash_SavePID(const All_PID_Controler *pid);
void Flash_LoadPID(All_PID_Controler *pid);
void ALL_Control_TunePidBySlider(uint32_t sliderId, float value);
void CheckAndSavePID(void);

/*
// 串口1
// 文本数据包
// [slider,id,gain]

// 例如 [slider,11,4514] 就是 Roll_Gyro ，Ki 设为 4514/1000 =4.514

1：Pitch_Angle，Kp       2：Pitch_Angle，Ki     3：Pitch_Angle，Kd
4：Pitch_Gyro ，Kp       5：Pitch_Gyro ，Ki     6：Pitch_Gyro ，Kd

7：Roll_Angle ，Kp       8：Roll_Angle ，Ki     9：Roll_Angle ，Kd
10：Roll_Gyro  ，Kp      11：Roll_Gyro ，Ki     12：Roll_Gyro ，Kd

13：Yaw_Angle ，Kp       14：Yaw_Angle ，Ki     15：Yaw_Angle ，Kd
16：Yaw_Gyro  ，Kp       17：Yaw_Gyro  ，Ki     18：Yaw_Gyro  ，Kd
*/






#endif /* FLASH_PID_H */