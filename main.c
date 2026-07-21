
#include "include.h"
#include <tim2_ppm.h>
#include <tim1_scheduler.h>
#include <PC13_LED.h>
#include <pwm.h>
#include <uart1.h>
#include <stdlib.h>
#include <mpu6500.h>
#include <systick_delay.h>
#include <mpu6500_filter.h>
#include <imu_bias_calib.h>
#include <mpu_zoom.h>
#include <attitude6axis.h>
#include <esc_calibration.h>
#include "pid.h"
#include <all_control.h>
#include "All_Data.h"

//          all_data
//          All_PID_Controler0
//          All_PID_run_date0

#define IMU_TASK_PERIOD_MS  (5)

#define ESC_AUTO_CALIBRATION         (0)       //首次使用或更换电调时建议打开，按文章流程自动完成解锁/行程校准



void IMU_Init(void)
{
    MPU6500_Init(); // 初始化MPU6500
    MPU6500_Filter_Init(&all_data.mpu_filter, 1000.0f / IMU_TASK_PERIOD_MS, 8.0f, 200); // 初始化滤波器组，采样频率 = 1000 / IMU_TASK_PERIOD_MS Hz，截止频率 ，预热次数
    IMU_BiasCalib_Init(&all_data.imu_bias_calib); //初始化IMU偏置校准与跟踪
    Attitude6Axis_Init(&all_data.attState, 2.0f, 0.005f); // 初始化姿态解算器
    
}

void Task_pm6500_Read(void)
{
    MPU6500_ReadAll(&all_data.mpu_data0); // 读取原始数据
    
    MPU6500_ConvertToPhysical(&all_data.mpu_data0, &all_data.Zoom_mpu_data0); // 转换为物理量
    
    MPU6500_Filter_ProcessEx(&all_data.Zoom_mpu_data0, &all_data.RF_Zoom_mpu_data0, &all_data.mpu_filter); // 滤波处理
    IMU_BiasCalib_Update(&all_data.imu_bias_calib, &all_data.RF_Zoom_mpu_data0, &all_data.BT_RF_Zoom_mpu_data0); // 偏置校准与跟踪
    
    Attitude6Axis_Update(&all_data.attState, &all_data.BT_RF_Zoom_mpu_data0, IMU_TASK_PERIOD_MS * 0.001f); // 姿态解算
    
}   

//==============================================================================
// brief 从串口接收缓冲区读取数据，回显并解析 [slider,id,gain] 命令
//==============================================================================
void Task_Uart1Echo_Process(void)
{
    uint8_t recvBuf[1024]; // 临时缓冲区，大小可根据实际调整
    uint16_t len;

    // 循环读取，直到缓冲区中没有新数据为止（防止多条命令堆积）
    while ((len = DMA_USART1_Read(recvBuf, sizeof(recvBuf) - 1)) > 0)
    {
        recvBuf[len] = '\0'; // 确保字符串结束

        // ---------- 回发（echo）----------
        DMA_USART1_SendString("Echo: ");
        DMA_USART1_Send(recvBuf, len);
        DMA_USART1_SendString("\r\n");

        // ---------- 解析命令 ----------
        // 查找 '[' 和 ']'
        char *pStart = strchr((char *)recvBuf, '[');
        char *pEnd   = strchr((char *)recvBuf, ']');

        if (pStart && pEnd && pEnd > pStart)
        {
            // 提取方括号内的内容
            size_t innerLen = pEnd - pStart - 1;
            if (innerLen > 0 && innerLen < sizeof(recvBuf))
            {
                char inner[64];
                memcpy(inner, pStart + 1, innerLen);
                inner[innerLen] = '\0';

                // 用逗号分割三个字段
                char *token = strtok(inner, ",");
                if (token && strcmp(token, "slider") == 0)
                {
                    token = strtok(NULL, ",");
                    if (token)
                    {
                        int sliderId = atoi(token);
                        token = strtok(NULL, ",");
                        if (token)
                        {
                            int gain = atoi(token);
                            // 调用 PID 调节接口
                            //ALL_Control_TunePidBySlider((uint32_t)sliderId, (float)(gain / 1000.0f));
                        }
                    }
                }
            }
        }
    }
    //DMA_USART1_SendString("123,ABC\r\n");
    
//    DMA_USART1_SendString("pitchDeg ");     USART1_SendInt((int)(attState.pitchDeg * 1000));    DMA_USART1_SendString(" \r\n");
//    DMA_USART1_SendString("rollDeg  ");     USART1_SendInt((int)(attState.rollDeg * 1000));     DMA_USART1_SendString(" \r\n");
//    DMA_USART1_SendString("yawDeg   ");     USART1_SendInt((int)(attState.yawDeg * 1000));      DMA_USART1_SendString(" \r\n");

    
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





int main()
{
    
    board_init();
    NVIC_Config();
    PPM_Init();
    PC13_LED_init();
    
    PWM_Init();
    if (ESC_AUTO_CALIBRATION != 0U)             //电调自动校准功能
    {
        ESC_CalibrateSequence(3000U, 2000U);    
    }
    else
    {
        ESC_Init();
    }
    
    
    
    DMA_USART1_Init(115200);
    
    systick_delay_ms(2000);
    
    IMU_Init();
    
    
    SCH_Init();
    //================================================================
    
    SCH_AddTask(PC13_LED_toggle         , 20                    , 14);
    SCH_AddTask(Task_pm6500_Read        , IMU_TASK_PERIOD_MS    , 10);
    SCH_AddTask(Task_Uart1Echo_Process  , 50                    , 13);
    //================================================================
    
 while (1)
  {
      TASK_ALLControl_Update(); 
  }
}
