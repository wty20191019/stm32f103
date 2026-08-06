#ifndef __ALL_CONTROL_H
#define __ALL_CONTROL_H


#include <pid.h>

#define PID_TASK_PERIOD_S     0.005f    //IMU任务周期，单位秒
#define PPM_MIN_US            (1000U)   //PPM输入的最小脉宽，单位微秒，通常为1000us
#define PPM_MAX_US            (2000U)   //PPM输入的最大脉宽，单位微秒，通常为2000us
#define PPM_MID_US            (1500U)   //PPM输入的中立脉宽，单位微秒，通常为1500us
#define PPM_DEADBAND_US       (50U)     //遥控器死区范围


typedef struct {

    PID_Handle_t Pitch_Angle_Control;
    PID_Handle_t Pitch_Gyro_Control;
    PID_Handle_t Roll_Angle_Control;
    PID_Handle_t Roll_Gyro_Control;
    PID_Handle_t Yaw_Angle_Control;
    PID_Handle_t Yaw_Gyro_Control;
    
} All_PID_Controler;


typedef struct {

    uint8_t pid_Init_flag;
    uint8_t USE_flash_pid;
    float Roll_Gyro_target;
    float Yaw_Gyro_target;
    float Roll_Angle_target;
    int16_t MotorA_Speed;
    int16_t MotorB_Speed;
    float Roll_Gyro_output;
    float Yaw_Gyro_output;

} All_PID_RUN_date;


extern All_PID_Controler All_PID_Controler0;
extern All_PID_RUN_date  All_PID_RUN_date0;


void TASK_ALLControl_Update(void);

#endif
