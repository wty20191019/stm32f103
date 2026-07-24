#ifndef ALL_CONTROL_H
#define ALL_CONTROL_H


#include "pid.h"  //包含PID控制器的定义和函数声明  PID_Handle_t
#include "tim2_ppm.h"
#include "mpu_All_Data.h"
#include <esc_calibration.h>




#define USE_Flash_PID_Parameter  (1) // 1:使用Flash中保存的PID参数，0:使用代码中定义的默认PID参数


#define CONTROL_DT_SEC        (0.005f)  //控制循环的时间间隔

//最大角度限制，单位度
#define ROLL_ANGLE_MAX_DEG    (10.0f)   //最大横滚角度，单位度
#define PITCH_ANGLE_MAX_DEG   (10.0f)   //最大俯仰角度，单位度

//最大角速度限制
#define PITCH_RATE_MAX_DPS    (270.0f)  //最大俯仰角速度
#define ROLL_RATE_MAX_DPS     (270.0f)  //最大横滚角速度
#define YAW_RATE_MAX_DPS      (30.0f)   //最大偏航角速度

#define PPM_MIN_RIN_US        (1050U)   //电机怠速时的脉宽

//遥控器PPM输入的脉宽范围，单位微秒
#define PPM_MIN_US            (1000U)   //PPM输入的最小脉宽，单位微秒，通常为1000us
#define PPM_MAX_US            (2000U)   //PPM输入的最大脉宽，单位微秒，通常为2000us
#define PPM_MID_US            (1500U)   //PPM输入的中立脉宽，单位微秒，通常为1500us
#define PPM_DEADBAND_US       (50U)     //遥控器死区范围


//模式切换的PPM脉宽阈值，单位微秒
#define MODE_SWITCH_LOW_US    (1000U)
#define MODE_SWITCH_MID_US    (1500U)
#define MODE_SWITCH_HIGH_US   (2000U)
#define MODE_SWITCH_D         (100U)

//LOCK/UNLOCK条件的PPM脉宽阈值，单位微秒
#define PPM_5_MID             (1500U)   //LOCK
#define PPM_D                 (100U)
#define LOCK_COUNT_THRESHOLD  (20U)    //用于计算摇杆（解锁/锁定）阈值的计数阈值 0.2s




typedef struct
{
    PID_Handle_t Pitch_Angle_Control;
    PID_Handle_t Pitch_Gyro_Control;
    PID_Handle_t Roll_Angle_Control;
    PID_Handle_t Roll_Gyro_Control;
    PID_Handle_t Yaw_Angle_Control;
    PID_Handle_t Yaw_Gyro_Control;
    
}All_PID_Controler;


typedef struct
{
    uint8_t PPM_frame_ready;
    uint8_t g_control_ready; 
    uint8_t g_control_mode; 
    uint8_t prev_g_control_mode;
    uint8_t ESC_lock_state; 
    float   yaw_target;
    uint16_t throttle;
    uint16_t run_throttle;
    uint16_t g_lock_count; 
    uint16_t g_unlock_count;
    float roll_set;
    float pitch_set;
    float yaw_error;
    float yaw_rate_set;
    float roll_rate_set;
    float pitch_rate_set;
    float pitch_out;
    float roll_out;
    float yaw_out;
    float motor1;
    float motor2;
    float motor3;
    float motor4;
    
}All_PID_run_date;

extern All_PID_Controler All_PID_Controler0;
extern All_PID_run_date All_PID_run_date0;

// 任务函数声明
void TASK_ALLControl_Update(void);



#endif
