
#include "include.h"
#include <tim2_ppm.h>
#include <tim1_scheduler.h>
#include <PC13_LED.h>
#include <pwm.h>
#include <uart1.h>
#include <stdlib.h>
#include <mpu6500.h>
#include <systick_delay.h>
#include <mpu_filter.h>
#include <imu_bias_calib.h>
#include <mpu_zoom.h>
#include <attitude6axis.h>
#include <esc_calibration.h>
#include "pid.h"
#include <all_control.h>
#include "mpu_All_Data.h"
#include <flash_pid.h>


//          mpu_all_data
//          All_PID_Controler0
//          All_PID_run_date0
//          PPM_Databuf
//          USE_Flash_PID_Parameter

#define IMU_TASK_PERIOD_MS  (5)

#define ESC_AUTO_CALIBRATION         (0)       //首次使用或更换电调时建议打开，按文章流程自动完成解锁/行程校准



void IMU_Init(void)
{
    MPU6500_Init(); // 初始化MPU6500
    MPU_Filter_Init(&mpu_all_data.mpu_filter, 1000.0f / IMU_TASK_PERIOD_MS, 30.0f, 25.0f, 200); // 滤波器组指针,采样频率,加速度截止频率,角速度截止频率,预热次数
    IMU_BiasCalib_Init(&mpu_all_data.imu_bias_calib); //初始化IMU偏置校准与跟踪
    Attitude6Axis_Init(&mpu_all_data.attState, 0.8f, 0.0005f); // 初始化姿态解算器
    
}

void Task_pm6500_Read(void)
{
    MPU6500_ReadAll(&mpu_all_data.mpu_data0); // 读取原始数据
    
    MPU6500_ConvertToPhysical(&mpu_all_data.mpu_data0, &mpu_all_data.Zoom_mpu_data0); // 转换为物理量
    
    MPU_Filter_ProcessEx(&mpu_all_data.Zoom_mpu_data0, &mpu_all_data.RF_Zoom_mpu_data0, &mpu_all_data.mpu_filter); // 滤波处理
    IMU_BiasCalib_Update(&mpu_all_data.imu_bias_calib, &mpu_all_data.RF_Zoom_mpu_data0, &mpu_all_data.BT_RF_Zoom_mpu_data0); // 偏置校准与跟踪
    
    Attitude6Axis_Update(&mpu_all_data.attState, &mpu_all_data.BT_RF_Zoom_mpu_data0, IMU_TASK_PERIOD_MS * 0.001f); // 姿态解算
    
}   

//==============================================================================
// brief 从串口接收缓冲区读取数据，回显并解析 [slider,id,gain] 命令
//==============================================================================
void Task_Uart1Echo_Process(void)
{
    uint8_t recvBuf[1024]; // 临时缓冲区，大小可根据实际调整
    uint16_t len;

    // 循环读取，直到缓冲区中没有新数据为止（防止多条命令堆积）
    while ((len = USART1_Read(recvBuf, sizeof(recvBuf) - 1)) > 0)
    {
        recvBuf[len] = '\0'; // 确保字符串结束

        // ---------- 回发（echo）----------
        USART1_SendString("Echo: ");
        USART1_Send(recvBuf, len);
        USART1_SendString("\r\n");

        // ---------- 解析命令 ----------
        int sliderId, gain;
        int keyId;
        char keyState[8];
        if (sscanf((char*)recvBuf, "[slider,%d,%d]", &sliderId, &gain) == 2)
        {
            ALL_Control_TunePidBySlider((uint32_t)sliderId, (float)(gain / 1000.0f));
        }
    }
    USART1_SendString("1A\r\n");
}

void NVIC_Config(void)
{

    /* 中断分组：2 位抢占优先级 + 2 位子优先级，共 4 级抢占 / 4 级子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    
    NVIC_InitTypeDef nvic;
    
    // 配置 TIM2 中断优先级
    nvic.NVIC_IRQChannel = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
    
    // 配置 EXTI15_10 中断优先级（PB11 属于此组）
    nvic.NVIC_IRQChannel = EXTI15_10_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 0; 
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
    
    // 配置 TIM1 调度器更中断优先级
    nvic.NVIC_IRQChannel = TIM1_UP_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

}

void Init_all(void)
{
    board_init();
    NVIC_Config();
    PPM_Init();
    PC13_LED_init();
    
    if (ESC_AUTO_CALIBRATION != 0U)             //电调自动校准功能
    {
        ESC_CalibrateSequence(3000U, 2000U);    
        systick_delay_ms(2000);
        ESC_SetChannelsUs(PPM_MIN_RIN_US, PPM_MIN_US, PPM_MIN_US, PPM_MIN_US); systick_delay_ms(2000);
        ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_RIN_US, PPM_MIN_US, PPM_MIN_US); systick_delay_ms(2000);
        ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_US, PPM_MIN_RIN_US, PPM_MIN_US); systick_delay_ms(2000);
        ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_US, PPM_MIN_US, PPM_MIN_RIN_US); systick_delay_ms(2000);
        
        ESC_SetChannelsUs(PPM_MIN_US, PPM_MIN_US, PPM_MIN_US, PPM_MIN_US);
    }
    else
    {
        ESC_Init();
    }
    
    USART1_Init(115200);
    systick_delay_ms(2000);PC13_LED_toggle();
    IMU_Init();;
    systick_delay_ms(2000);PC13_LED_toggle();
    Flash_Init();
}


int main()
{
    
    Init_all();
    
    SCH_Init();
    //================================================================
    SCH_AddTask(Task_pm6500_Read        , IMU_TASK_PERIOD_MS    , 10);
    SCH_AddTask(TASK_ALLControl_Update  , IMU_TASK_PERIOD_MS    , 10);
    SCH_AddTask(CheckAndSavePID         , 5000                  , 12);
    SCH_AddTask(PC13_LED_toggle         , 20                    , 14);
    
    //================================================================
    
     while (1)
    {
        Task_Uart1Echo_Process();
        systick_delay_ms(50);
    }
    
}
