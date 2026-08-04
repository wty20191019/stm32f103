#include <all_control.h>
#include <flash_pid.h>


All_PID_Controler All_PID_Controler0;

All_PID_RUN_date All_PID_RUN_date0 =
{
    .pid_Init_flag = 0,
    .USE_flash_pid = 1,
    .IMU_TASK_PERIOD_S =0.005f,
    .Pitch_Gyro_target = 0.0f,
    .Yaw_Gyro_target = 0.0f,
    .Pitch_Angle_target = 0.0f
        
};



void PID_Init_0(void)
{
    
    
    if(All_PID_RUN_date0.pid_Init_flag == 1)
    {
        return;
    }
    
    if (All_PID_RUN_date0.USE_flash_pid == 0)
    {
        
    PID_Init(&All_PID_Controler0.Pitch_Angle_Control, 1, 0, 0, 200, 50, 1);
    PID_Init(&All_PID_Controler0.Pitch_Gyro_Control, 1, 0, 0, 200, 50, 1);
    PID_Init(&All_PID_Controler0.Roll_Angle_Control, 1, 0, 0, 200, 50, 1);
    PID_Init(&All_PID_Controler0.Roll_Gyro_Control, 1, 0, 0, 200, 50, 1);
    PID_Init(&All_PID_Controler0.Yaw_Angle_Control, 1, 0, 0, 200, 50, 1);
    PID_Init(&All_PID_Controler0.Yaw_Gyro_Control, 1, 0, 0, 200, 50, 1);
    
    PID_Reset(&All_PID_Controler0.Pitch_Angle_Control);
    PID_Reset(&All_PID_Controler0.Pitch_Gyro_Control);
    PID_Reset(&All_PID_Controler0.Roll_Angle_Control);
    PID_Reset(&All_PID_Controler0.Roll_Gyro_Control);
    PID_Reset(&All_PID_Controler0.Yaw_Angle_Control);
    PID_Reset(&All_PID_Controler0.Yaw_Gyro_Control);
    
    Flash_SavePID(&All_PID_Controler0);
        
    }
    else
    {
        
        Flash_LoadPID(&All_PID_Controler0);
        
    }
    
    All_PID_RUN_date0.pid_Init_flag = 1;
    
}


void get_target(void)
{

    
    

}

void PID_Update_0(void)
{
    PID_Update(&All_PID_Controler0.Pitch_Gyro_Control, 0, 0, All_PID_RUN_date0.IMU_TASK_PERIOD_S);
    PID_Update(&All_PID_Controler0.Yaw_Gyro_Control, 0, 0, All_PID_RUN_date0.IMU_TASK_PERIOD_S);
    
    PID_Update(&All_PID_Controler0.Pitch_Angle_Control, 0, 0, All_PID_RUN_date0.IMU_TASK_PERIOD_S);
    
}


void TASK_ALLControl_Update(void)
{
    
    PID_Init_0();
    
    PID_Update_0();
    
    
    
    
    
}

