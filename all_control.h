#ifndef ALL_CONTROL_H
#define ALL_CONTROL_H


#include "pid.h"  //包含PID控制器的定义和函数声明  PID_Handle_t
#include "pid.h"
#include "tim2_ppm.h"
#include "All_Data.h"
#include <esc_calibration.h>



#define USE_Flash_PID_Parameter  (0) // 1:使用Flash中保存的PID参数，0:使用代码中定义的默认PID参数


#define CONTROL_DT_SEC        (0.005f)  //控制循环的时间间隔

//最大角度限制，单位度
#define ROLL_ANGLE_MAX_DEG    (10.0f)   //最大横滚角度，单位度
#define PITCH_ANGLE_MAX_DEG   (10.0f)   //最大俯仰角度，单位度

//pid参数的最大输出值
#define PITCH_RATE_MAX_DPS    (270.0f)  //最大俯仰角速度PID，单位度每秒
#define ROLL_RATE_MAX_DPS     (270.0f)  //最大横滚角速度PID，单位度每秒
#define YAW_RATE_MAX_DPS      (30.0f)   //最大偏航角速度PID，单位度每秒

#define PITCH_PID_OUTPUT_MAX  (400.0f)  //PITCH_PID输出max
#define ROLL_PID_OUTPUT_MAX   (400.0f)  //ROLL_PID输出max
#define YAW_PID_OUTPUT_MAX    (400.0f)  //YAW_PID输出max

#define PID_OUTPUT_MIN        (-400.0f) //PID输出最小值
#define PID_OUTPUT_MAX        (400.0f)  //PID输出最大值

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

static All_PID_Controler All_PID_Controler0;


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
    
    
}All_PID_run_date;  

static All_PID_run_date All_PID_run_date0= {
    .PPM_frame_ready = 0, //PPM帧是否就绪，0:未就绪，1:已就绪
    .g_control_ready = 0, //PID控制器是否初始化完成，0:未初始化，1:已初始化
    .g_control_mode = 0,  //控制模式，0:角度环+角速度环，1:仅角速度环
    .prev_g_control_mode = 0, //上一次的控制模式
    .ESC_lock_state = 1,   //电机状态，0:解锁，1:锁定
    .yaw_target = 0.0f, //偏航角目标值
    .throttle = PPM_MIN_US, //油门值(读取)
    .run_throttle = PPM_MIN_US, //实际运行的油门值
    .g_lock_count = 0, //锁定计数器
    .g_unlock_count = 0, //解锁计数器
    .roll_set = 0.0f, //横滚角目标值
    .pitch_set = 0.0f, //俯仰角目标值
    .yaw_error = 0.0f, //偏航角误差
    .yaw_rate_set = 0.0f, //角速度设定值由偏航角PID输出得到
    .roll_rate_set = 0.0f, //角速度设定值由角度PID输出得到
    .pitch_rate_set = 0.0f, //角速度设定值由角度PID输出得到
    .pitch_out = 0.0f,//俯仰角速度PID输出
    .roll_out = 0.0f,//横滚角速度PID输出
    .yaw_out = 0.0f//偏航角速度PID输出
        
    };



// 任务函数声明
void TASK_ALLControl_Update(void);



#endif
