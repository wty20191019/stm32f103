#ifndef __ALL_CONTROL_H
#define __ALL_CONTROL_H


#include <pid.h>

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
    float IMU_TASK_PERIOD_S;
    float Pitch_Gyro_target;
    float Yaw_Gyro_target;
    float Pitch_Angle_target;

} All_PID_RUN_date;


extern All_PID_Controler All_PID_Controler0;
extern All_PID_RUN_date  All_PID_RUN_date0;


void TASK_ALLControl_Update(void);

#endif
