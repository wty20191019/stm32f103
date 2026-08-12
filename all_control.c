#include <all_control.h>
#include <flash_pid.h>
#include <tim2_ppm.h>
#include <mpu_All_Data.h>
#include <Motor.h>
#include <pwm.h>


All_PID_Controler All_PID_Controler0;

All_PID_RUN_date All_PID_RUN_date0 =
{
    . pid_Init_flag     = 0,
    . USE_flash_pid     = 1,
    . Pitch_Gyro_target = 0,
    . Roll_Gyro_target  = 0,
    . Pitch_Gyro_output = 0,
    . Roll_Gyro_output  = 0,
    . Pitch_G90_output  = 0,
    . Roll_G90_output   = 0,
    . Thrust_output     = 0,
    . PitchRoll_Gyro_K  = 0,
    . Fly_Mode          = 1,
    . Go_to_fly_flag    = 0,
};




//将输入值限制在指定范围内  uint16_t
static uint16_t ClampPulse(uint16_t value, uint16_t min_value, uint16_t max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }

    return value;
}
//将输入值限制在指定范围内  float
static float ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

//将PPM输入值映射到指定的输出范围内
static float MapPpmToFloat(uint16_t input, float out_min, float out_max)
{
    float clamped = (float)ClampPulse(input, PPM_MIN_US, PPM_MAX_US);
    float span_in = (float)(PPM_MAX_US - PPM_MIN_US);
    float span_out = out_max - out_min;

    return out_min + ((clamped - (float)PPM_MIN_US) * span_out / span_in);
}

//将输入值映射到指定的输出范围内
static float MapInputToFloat(float input, float input_min, float input_max, float out_min, float out_max)
{
    float clamped = ClampFloat(input, input_min, input_max);
    float span_in = input_max - input_min;
    float span_out = out_max - out_min;
    return out_min + ((clamped - input_min) * span_out / span_in);
}

//应用PPM死区，避免在中立附近产生小的输入值导致飞控系统产生不必要的响应
static uint16_t ApplyPpmDeadband(uint16_t input)
{
    uint16_t clamped = ClampPulse(input, PPM_MIN_US, PPM_MAX_US);
    if (clamped > PPM_MID_US)
    {
        if ((clamped - PPM_MID_US) <= PPM_DEADBAND_US)
        {
            return PPM_MID_US;
        }
    }
    else
    {
        if ((PPM_MID_US - clamped) <= PPM_DEADBAND_US) 
        {
            return PPM_MID_US;
        }
    }

    return clamped;
}





void PID_Init_0(void)
{
    
    
    if(All_PID_RUN_date0.pid_Init_flag == 1)
    {
        return;
    }
    
    if (All_PID_RUN_date0.USE_flash_pid == 0)
    {
        
//    PID_Init(&All_PID_Controler0.Pitch_Angle_Control, 1, 0, 0, 200, 50, 1);
    PID_Init(&All_PID_Controler0.Pitch_Gyro_Control, 1, 0.5, 0.01, 300, 50, 0.9);
//    PID_Init(&All_PID_Controler0.Roll_Angle_Control , 1, 0, 0, 500.00   , 500, 1);
    PID_Init(&All_PID_Controler0.Roll_Gyro_Control  , 1, 0.5, 0.01 , 300 ,50 , 0.9 );
//    PID_Init(&All_PID_Controler0.Yaw_Angle_Control, 1, 0, 0, 200, 50, 1);
//    PID_Init(&All_PID_Controler0.Yaw_Gyro_Control   , 1, 0, 0, 19999.00 , 500, 1);
    
//    PID_Reset(&All_PID_Controler0.Pitch_Angle_Control);
//    PID_Reset(&All_PID_Controler0.Pitch_Gyro_Control);
//    PID_Reset(&All_PID_Controler0.Roll_Angle_Control);
//    PID_Reset(&All_PID_Controler0.Roll_Gyro_Control);
//    PID_Reset(&All_PID_Controler0.Yaw_Angle_Control);
    PID_Reset(&All_PID_Controler0.Yaw_Gyro_Control);
    
    Flash_SavePID(&All_PID_Controler0);
        
    }
    else
    {
        Flash_LoadPID(&All_PID_Controler0);
    }
    
    All_PID_RUN_date0.pid_Init_flag = 1;
    
}


void get_target0(void)
{

    All_PID_RUN_date0.PitchRoll_Gyro_K  =  MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[7]), 1.0f, 8.0f);
    All_PID_RUN_date0.Pitch_Gyro_target = MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[1]), -30.0f*All_PID_RUN_date0.PitchRoll_Gyro_K, 30.0f*All_PID_RUN_date0.PitchRoll_Gyro_K);
    All_PID_RUN_date0.Roll_Gyro_target  = MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[0]), -30.0f*All_PID_RUN_date0.PitchRoll_Gyro_K, 30.0f*All_PID_RUN_date0.PitchRoll_Gyro_K);

}

void PID_Update_0(void)
{
    All_PID_RUN_date0.Pitch_Gyro_output =  PID_Update(&All_PID_Controler0.Pitch_Gyro_Control, All_PID_RUN_date0.Pitch_Gyro_target, mpu_all_data.BT_RF_mpu_data0.gyro_y, PID_TASK_PERIOD_S);
    All_PID_RUN_date0.Roll_Gyro_output  =  PID_Update(&All_PID_Controler0.Roll_Gyro_Control, All_PID_RUN_date0.Roll_Gyro_target, - mpu_all_data.BT_RF_mpu_data0.gyro_x, PID_TASK_PERIOD_S);

}

void swich_fly_mode(void)
{
    if (ApplyPpmDeadband(PPM_Databuf[6])  <=  (PPM_MID_US - PPM_BAND_US))
    {
        
        All_PID_RUN_date0.Fly_Mode = 0;
        
    }
    else
    {
        
        All_PID_RUN_date0.Fly_Mode = 1;//角速度
        
    }
    
    if (ApplyPpmDeadband(PPM_Databuf[4])  <=  (PPM_MID_US - PPM_BAND_US))
    {
        
        All_PID_RUN_date0.Go_to_fly_flag = 0; //停止飞行
        
    }
    else
    {
        if (ApplyPpmDeadband(PPM_Databuf[2]) <=  (PPM_MID_US - PPM_DEADBAND_US))
        {
            All_PID_RUN_date0.Go_to_fly_flag = 1;//开始飞行
        }
    }
    
    
    
}

void AirPlane_run(void)
{
    
    if (All_PID_RUN_date0.Fly_Mode == 1) //角速度
    {
        All_PID_RUN_date0.Pitch_G90_output = MapInputToFloat(All_PID_RUN_date0.Pitch_Gyro_output, -300.0f, 300.0f, 500.0f, 2500.0f);
        All_PID_RUN_date0.Roll_G90_output = MapInputToFloat(All_PID_RUN_date0.Roll_Gyro_output, -300.0f, 300.0f, 500.0f, 2500.0f);
    
        All_PID_RUN_date0.Thrust_output = MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[3]), 1000.0f, 2000.0f);
    }
    else if (All_PID_RUN_date0.Fly_Mode == 0)
    {
        
        All_PID_RUN_date0.Pitch_G90_output =  MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[1]), 500.0f, 2500.0f);
        All_PID_RUN_date0.Roll_G90_output =  MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[0]), 500.0f, 2500.0f);
        
        All_PID_RUN_date0.Thrust_output = MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[3]), 1000.0f, 2000.0f);
    }
    
    if (All_PID_RUN_date0.Go_to_fly_flag == 1)
    {
        PWM_Set(    All_PID_RUN_date0.Thrust_output,
            All_PID_RUN_date0.Pitch_G90_output,
            All_PID_RUN_date0.Roll_G90_output,
            1500);
    }
    else
    {
        PWM_Set(    1000,
                    1500,
                    1500,
                    1500);
    }
    
    
}
void TASK_ALLControl_Update(void)
{
    
    PID_Init_0();
    
    get_target0();
    
    PID_Update_0();
    
    swich_fly_mode();
        
    AirPlane_run();
    
    
}

