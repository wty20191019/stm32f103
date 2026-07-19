#ifndef __PPM_H
#define __PPM_H

#include <stm32f10x.h>


// 1:启用PPM接收，0:禁用PPM接收
#define PPM_ENABLE  1  

    #if (PPM_ENABLE == 1)

    

    /* 可配置参数 */
    #define PPM_CHANNEL_NUM     10          // 通道数量（参考代码为10）
    #define PPM_FRAME_START_US  2500        // 帧起始阈值（微秒）
    #define PPM_FRAME_END_US    2000        // 帧结束阈值（微秒）
    #define PPM_MIN_VALID_US    800         // 有效脉宽最小值
    #define PPM_MAX_VALID_US    2200        // 有效脉宽最大值

    /* 外部全局变量 —— 解码后的通道数据 */
    extern volatile uint16_t PPM_Databuf[PPM_CHANNEL_NUM];
    extern volatile uint8_t  ppm_frame_ready; // 新帧就绪标志

    /* 公共接口 */
    void        PPM_Init(void); // 初始化TIM2和EXTI
    uint16_t    PPM_GetChannel(uint8_t ch); // 获取指定通道值（微秒）
    uint8_t     PPM_IsFrameReady(void); // 查询帧就绪标志
    void        PPM_ClearFrameReady(void); // 清除帧就绪标志

    #endif 

#endif

