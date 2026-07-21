#include "all_control.h"
#include <flash_pid.h>



All_PID_Controler All_PID_Controler0;


All_PID_run_date All_PID_run_date0 = {
    .PPM_frame_ready = 0,//PPM帧是否就绪，0:未就绪，1:已就绪
    .g_control_ready = 0,//PID控制器是否初始化完成，0:未初始化，1:已初始化
    .g_control_mode = 0, //控制模式，0:角度环+角速度环，1:仅角速度环
    .prev_g_control_mode = 0,//上一次的控制模式
    .ESC_lock_state = 1, //电机状态，0:解锁，1:锁定
    .yaw_target = 0.0f,//偏航角目标值
    .throttle = PPM_MIN_US,//油门值(读取)
    .run_throttle = PPM_MIN_US,//实际运行的油门值
    .g_lock_count = 0,//锁定计数器
    .g_unlock_count = 0,//解锁计数器
    .roll_set = 0.0f,//横滚角目标值
    .pitch_set = 0.0f,//俯仰角目标值
    .yaw_error = 0.0f,//偏航角误差
    .yaw_rate_set = 0.0f,//角速度设定值由偏航角PID输出得到
    .roll_rate_set = 0.0f,//角速度设定值由角度PID输出得到
    .pitch_rate_set = 0.0f,//角速度设定值由角度PID输出得到
    .pitch_out = 0.0f,//俯仰角速度PID输出
    .roll_out = 0.0f, //横滚角速度PID输出
    .yaw_out = 0.0f//偏航角速度PID输出
        
};



//将输入值限制在指定范围内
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

//将输入值限制在指定范围内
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




void AllControl_Init(void)
{
    if (USE_Flash_PID_Parameter)//===============================================
    {
        // 从Flash中读取PID参数并初始化
        Flash_LoadPID(&All_PID_Controler0);
    }
    else
    {
        //角度环PID参数
        PID_Init(&All_PID_Controler0.Pitch_Angle_Control    , 1.00f, 0.00f, 0.00f, -PITCH_RATE_MAX_DPS      , PITCH_RATE_MAX_DPS    );
        PID_Init(&All_PID_Controler0.Roll_Angle_Control     , 1.00f, 0.00f, 0.00f, -ROLL_RATE_MAX_DPS       , ROLL_RATE_MAX_DPS     );
        PID_Init(&All_PID_Controler0.Yaw_Angle_Control      , 1.00f, 0.00f, 0.00f, -YAW_RATE_MAX_DPS        , YAW_RATE_MAX_DPS      );

        //角速度环PID参数
        PID_Init(&All_PID_Controler0.Pitch_Gyro_Control     , 1.00f, 0.00f, 0.00f, -PITCH_PID_OUTPUT_MAX    , PITCH_PID_OUTPUT_MAX  );
        PID_Init(&All_PID_Controler0.Roll_Gyro_Control      , 1.00f, 0.00f, 0.00f, -ROLL_PID_OUTPUT_MAX     , ROLL_PID_OUTPUT_MAX   );
        PID_Init(&All_PID_Controler0.Yaw_Gyro_Control       , 1.00f, 0.00f, 0.00f, -YAW_PID_OUTPUT_MAX      , YAW_PID_OUTPUT_MAX    );
        
        Flash_SavePID(&All_PID_Controler0);
        
    }
    
    All_PID_run_date0.g_control_ready = 1U;
    All_PID_run_date0.yaw_target = all_data.attState.yawDeg; //初始化偏航角目标值为当前偏航角
    
}



void TASK_ALLControl_Update(void)
{
    //如果PID控制器未初始化完成，先进行初始化
    if (All_PID_run_date0.g_control_ready == 0U)
    {
        AllControl_Init();
    }
    

    if ( PPM_IsFrameReady() )
    {
        All_PID_run_date0.PPM_frame_ready = 1;
    }

    // PPM_ready ===========================================================================
    // PPM_ready ===========================================================================
    if (All_PID_run_date0.PPM_frame_ready == 1U)//PPM_ready
    {
        
        // 读取油门值，并限制在最小和最大范围内=============================================
        All_PID_run_date0.throttle = ClampPulse(PPM_Databuf[2], PPM_MIN_US, PPM_MAX_US);
        
        
        // 模式切换：中间区域保持当前模式(避免抖动)=========================================
        uint16_t mode_ppm = ClampPulse(PPM_Databuf[4], PPM_MIN_US, PPM_MAX_US);
        All_PID_run_date0.prev_g_control_mode = All_PID_run_date0.g_control_mode;
        if (((MODE_SWITCH_LOW_US + MODE_SWITCH_D) > mode_ppm) && (mode_ppm > (MODE_SWITCH_LOW_US - MODE_SWITCH_D)))
        {
            All_PID_run_date0.g_control_mode = 1; //仅角速度环
        }
        else if (((MODE_SWITCH_MID_US + MODE_SWITCH_D) > mode_ppm) && (mode_ppm > (MODE_SWITCH_MID_US - MODE_SWITCH_D)))
        {
            All_PID_run_date0.g_control_mode = 0;//角度环+角速度环
        }
        else if (((MODE_SWITCH_HIGH_US + MODE_SWITCH_D) > mode_ppm) && (mode_ppm > (MODE_SWITCH_HIGH_US - MODE_SWITCH_D)))
        {
            All_PID_run_date0.g_control_mode = 0; //角度环+角速度环
        }
        
        if (All_PID_run_date0.g_control_mode != All_PID_run_date0.prev_g_control_mode)
        {
            // 切换模式时重置 PID，避免状态突变
            PID_Reset(&All_PID_Controler0.Roll_Angle_Control);
            PID_Reset(&All_PID_Controler0.Pitch_Angle_Control);
            PID_Reset(&All_PID_Controler0.Yaw_Angle_Control);
            PID_Reset(&All_PID_Controler0.Roll_Gyro_Control);
            PID_Reset(&All_PID_Controler0.Pitch_Gyro_Control);
            PID_Reset(&All_PID_Controler0.Yaw_Gyro_Control);
            All_PID_run_date0.yaw_target = all_data.attState.yawDeg;
        }
        
        
        // 锁定与解锁逻辑=================================================================
        if (All_PID_run_date0.ESC_lock_state == 1U) // 当前处于锁定状态
        {
            // 解锁条件
            if (ClampPulse(PPM_Databuf[5], PPM_MIN_US, PPM_MAX_US) < PPM_5_MID)
            {                 
                if (ClampPulse(PPM_Databuf[2], PPM_MIN_US, PPM_MAX_US)    <  (PPM_MIN_US + PPM_D))
                {
                    All_PID_run_date0.g_unlock_count++;
                    
                }
            }
            else
            {
                All_PID_run_date0.g_unlock_count = 0U;
            }
            All_PID_run_date0.g_lock_count = 0U;

            if (All_PID_run_date0.g_unlock_count > LOCK_COUNT_THRESHOLD)
            {
                All_PID_run_date0.ESC_lock_state = 0U;
                All_PID_run_date0.g_unlock_count = 0U;

                // 解锁时重置 PID 状态，避免积分累积/微分突变
                PID_Reset(&All_PID_Controler0.Roll_Angle_Control);
                PID_Reset(&All_PID_Controler0.Pitch_Angle_Control);
                PID_Reset(&All_PID_Controler0.Yaw_Angle_Control);
                PID_Reset(&All_PID_Controler0.Roll_Gyro_Control);
                PID_Reset(&All_PID_Controler0.Pitch_Gyro_Control);
                PID_Reset(&All_PID_Controler0.Yaw_Gyro_Control);
                All_PID_run_date0.yaw_target = all_data.attState.yawDeg;
            }
        
            // 锁定时强制电机最小，并直接返回
            ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_US, PPM_MIN_US, PPM_MIN_US);
            All_PID_run_date0.run_throttle = PPM_MIN_US;
            
        }
        else if(All_PID_run_date0.ESC_lock_state == 0U) // ESC_lock == 0U 当前处于解锁状态
        {
            All_PID_run_date0.run_throttle = All_PID_run_date0.throttle;

            // 锁定条件
            if (ClampPulse(PPM_Databuf[5], PPM_MIN_US, PPM_MAX_US)  > PPM_5_MID)
            {
                All_PID_run_date0.g_lock_count++;
            }
            else
            {
                All_PID_run_date0.g_lock_count = 0U;
            }
            All_PID_run_date0.g_unlock_count = 0U;

            if (All_PID_run_date0.g_lock_count > LOCK_COUNT_THRESHOLD)
            {
                All_PID_run_date0.ESC_lock_state = 1U;
                All_PID_run_date0.g_lock_count = 0U;

                PID_Reset(&All_PID_Controler0.Roll_Angle_Control);
                PID_Reset(&All_PID_Controler0.Pitch_Angle_Control);
                PID_Reset(&All_PID_Controler0.Yaw_Angle_Control);
                PID_Reset(&All_PID_Controler0.Roll_Gyro_Control);
                PID_Reset(&All_PID_Controler0.Pitch_Gyro_Control);
                PID_Reset(&All_PID_Controler0.Yaw_Gyro_Control);
                All_PID_run_date0.yaw_target = all_data.attState.yawDeg;
                ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_US, PPM_MIN_US, PPM_MIN_US);
                All_PID_run_date0.run_throttle = PPM_MIN_US;
                
            }
        }
        
    }
    // PPM_ready ==================================================================PPM_ready
    // PPM_ready ==================================================================PPM_ready
    
    
    
    //模式选择：角度环+角速度环 或 仅角速度环=============================================
    if (All_PID_run_date0.g_control_mode == 0)//角度环+角速度环
    {
        // 自稳：摇杆 -> 角度目标 -> 角速度目标
        All_PID_run_date0.roll_set  = -MapPpmToFloat(ApplyPpmDeadband(ClampPulse(PPM_Databuf[0], PPM_MIN_US, PPM_MAX_US)), -ROLL_ANGLE_MAX_DEG, ROLL_ANGLE_MAX_DEG);
        All_PID_run_date0.pitch_set = MapPpmToFloat(ApplyPpmDeadband(ClampPulse(PPM_Databuf[1], PPM_MIN_US, PPM_MAX_US)), -PITCH_ANGLE_MAX_DEG, PITCH_ANGLE_MAX_DEG);

        // 偏航：摇杆给“角速度”，积分成角度目标(偏航保持)
        {
            float yaw_rate_cmd = MapPpmToFloat(ApplyPpmDeadband(ClampPulse(PPM_Databuf[3], PPM_MIN_US, PPM_MAX_US)), -YAW_RATE_MAX_DPS, YAW_RATE_MAX_DPS);
            All_PID_run_date0.yaw_target += yaw_rate_cmd * CONTROL_DT_SEC;
        }

        All_PID_run_date0.yaw_error = All_PID_run_date0.yaw_target - all_data.attState.yawDeg;
        if (All_PID_run_date0.yaw_error > 180.0f)
        {
            All_PID_run_date0.yaw_target -= 360.0f;
        }
        else if (All_PID_run_date0.yaw_error < -180.0f)
        {
            All_PID_run_date0.yaw_target += 360.0f;
        }

        // 角度 PID 计算得到角速度设定值
        All_PID_run_date0.roll_rate_set  = PID_Update(&All_PID_Controler0.Roll_Angle_Control, All_PID_run_date0.roll_set, all_data.attState.rollDeg, CONTROL_DT_SEC);
        All_PID_run_date0.pitch_rate_set = PID_Update(&All_PID_Controler0.Pitch_Angle_Control, All_PID_run_date0.pitch_set, all_data.attState.pitchDeg, CONTROL_DT_SEC);
        All_PID_run_date0.yaw_rate_set   = PID_Update(&All_PID_Controler0.Yaw_Angle_Control, All_PID_run_date0.yaw_target, all_data.attState.yawDeg, CONTROL_DT_SEC);
        //yaw_rate_set   = MapPpmToFloat(ApplyPpmDeadband(PPM_Databuf[3]), -YAW_RATE_MAX_DPS, YAW_RATE_MAX_DPS);
    }
    else if(All_PID_run_date0.g_control_mode == 1)// 仅角速度环
    {
        // 角速度：摇杆直接给角速度
        All_PID_run_date0.roll_rate_set  = -MapPpmToFloat(ApplyPpmDeadband(ClampPulse(PPM_Databuf[0], PPM_MIN_US, PPM_MAX_US)), -ROLL_RATE_MAX_DPS, ROLL_RATE_MAX_DPS);
        All_PID_run_date0.pitch_rate_set = MapPpmToFloat(ApplyPpmDeadband(ClampPulse(PPM_Databuf[1], PPM_MIN_US, PPM_MAX_US)), -PITCH_RATE_MAX_DPS, PITCH_RATE_MAX_DPS);
        All_PID_run_date0.yaw_rate_set   = MapPpmToFloat(ApplyPpmDeadband(ClampPulse(PPM_Databuf[3], PPM_MIN_US, PPM_MAX_US)), -YAW_RATE_MAX_DPS, YAW_RATE_MAX_DPS);

        // 角速度模式下保持 yaw_target 跟随当前 yaw，方便切回自稳不跳变
        All_PID_run_date0.yaw_target = all_data.attState.yawDeg;
    }
    
    
    
        //角速度PID计算得到最终的控制输出
        All_PID_run_date0.roll_out        = PID_Update(&All_PID_Controler0.Roll_Gyro_Control, All_PID_run_date0.roll_rate_set, all_data.BT_RF_Zoom_mpu_data0.gyro_y, CONTROL_DT_SEC);
        All_PID_run_date0.pitch_out       = PID_Update(&All_PID_Controler0.Pitch_Gyro_Control, All_PID_run_date0.pitch_rate_set, all_data.BT_RF_Zoom_mpu_data0.gyro_x, CONTROL_DT_SEC);
        All_PID_run_date0.yaw_out         = PID_Update(&All_PID_Controler0.Yaw_Gyro_Control, All_PID_run_date0.yaw_rate_set, all_data.BT_RF_Zoom_mpu_data0.gyro_z, CONTROL_DT_SEC);

        All_PID_run_date0.roll_out        = ClampFloat(All_PID_run_date0.roll_out, PID_OUTPUT_MIN, PID_OUTPUT_MAX);
        All_PID_run_date0.pitch_out       = ClampFloat(All_PID_run_date0.pitch_out, PID_OUTPUT_MIN, PID_OUTPUT_MAX);
        All_PID_run_date0.yaw_out         = ClampFloat(All_PID_run_date0.yaw_out, PID_OUTPUT_MIN, PID_OUTPUT_MAX);
    
    
    if (All_PID_run_date0.ESC_lock_state == 1U) // 当前处于锁定状态
    {
        ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_US, PPM_MIN_US, PPM_MIN_US);
    }
    else // ESC_lock == 0U 当前处于解锁状态
    {
        float motor1 = (float)All_PID_run_date0.run_throttle + All_PID_run_date0.pitch_out - All_PID_run_date0.roll_out + All_PID_run_date0.yaw_out;
        float motor2 = (float)All_PID_run_date0.run_throttle - All_PID_run_date0.pitch_out - All_PID_run_date0.roll_out - All_PID_run_date0.yaw_out;
        float motor3 = (float)All_PID_run_date0.run_throttle - All_PID_run_date0.pitch_out + All_PID_run_date0.roll_out + All_PID_run_date0.yaw_out;
        float motor4 = (float)All_PID_run_date0.run_throttle + All_PID_run_date0.pitch_out + All_PID_run_date0.roll_out - All_PID_run_date0.yaw_out;
 
        ESC_SetChannelsUs
            (
                ClampPulse((uint16_t)motor1, PPM_MIN_RIN_US, PPM_MAX_US),
                ClampPulse((uint16_t)motor2, PPM_MIN_RIN_US, PPM_MAX_US),
                ClampPulse((uint16_t)motor3, PPM_MIN_RIN_US, PPM_MAX_US),
                ClampPulse((uint16_t)motor4, PPM_MIN_RIN_US, PPM_MAX_US)
            );
        
    }
    
    
    
}

