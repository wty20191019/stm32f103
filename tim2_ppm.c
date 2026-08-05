#include "tim2_ppm.h"
#include "include.h"


#if (PPM_ENABLE == 1)

/* 全局变量定义 */
volatile uint16_t PPM_Databuf[PPM_CHANNEL_NUM];
volatile uint8_t  ppm_frame_ready = 0;

/* 私有变量 */
static uint32_t time_us = 0; // 32位微秒时间（由TIM2+溢出中断合成）
static uint32_t last_time_us = 0;
static uint8_t  sample_index = 0;
static uint8_t  decoding_active = 0; // 相当于参考代码中的 PPM_Is_Okay
static uint16_t temp_buf[PPM_CHANNEL_NUM];

/* 内部函数声明 */
static void TIM2_Config(void);
static void EXTI_PB11_Config(void); // 改名为 PB11 配置
static void PPM_NVIC_Config(void); // 新增：统一优先级配置

/* 初始化 */
void PPM_Init(void)
{
    TIM2_Config();
    EXTI_PB11_Config(); // 调用新函数
    
    
    // 清零所有状态
    time_us = 0;
    last_time_us = 0;
    sample_index = 0;
    decoding_active = 0;
    ppm_frame_ready = 0;
    for (uint8_t i = 0; i < PPM_CHANNEL_NUM; i++)
    {
        PPM_Databuf[i] = 0;
        temp_buf[i] = 0;
    }
}

/* 获取通道值 */
uint16_t PPM_GetChannel(uint8_t ch)
{
    if (ch >= PPM_CHANNEL_NUM) return 0;
    return PPM_Databuf[ch];
}

/* 查询帧就绪 */
uint8_t PPM_IsFrameReady(void)
{
    return ppm_frame_ready;
}


/* 清除帧就绪 */
void PPM_ClearFrameReady(void)
{
    ppm_frame_ready = 0;
}

/* ---------- 硬件初始化 ---------- */

static void TIM2_Config(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    
    // 定时器配置：72MHz / 72 = 1MHz → 1us
    TIM_TimeBaseStructure.TIM_Period = 0xFFFF; // 16位自动重装
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1; // 1us计数
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    
    // 使能更新中断（用于扩展32位时间）
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
    
    TIM_Cmd(TIM2, ENABLE);
}

static void EXTI_PB11_Config(void)                     // 改为 PB11 配置
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE); // GPIOB 时钟
    
    // PB11 上拉输入
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    
    // 映射到 EXTI11
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource11);
    
    // EXTI11 上升沿触发
    EXTI_InitStructure.EXTI_Line = EXTI_Line11;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);
    // 注意：此处不再配置 NVIC，由统一函数处理
}


/* ---------- 中断服务函数 ---------- */

// TIM2更新中断：每65536us触发一次，累加高位时间
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        time_us += 65536; // 高位累加
    }
}

// 外部中断：PB11 上升沿 -> EXTI15_10_IRQHandler
void EXTI15_10_IRQHandler(void)                         // 修改中断函数名
{
    if (EXTI_GetITStatus(EXTI_Line11) != RESET)         // 检查 Line11
    {
        EXTI_ClearITPendingBit(EXTI_Line11);
        
        // 获取当前32位微秒时间 = 高位 + 当前CNT
        uint32_t now = time_us + TIM_GetCounter(TIM2);
        uint32_t delta = now - last_time_us; // 时间差
        last_time_us = now;
        
        // ---- 状态机 ----
        if (decoding_active)
        {
            // 正在解码中
            if (delta >= PPM_MIN_VALID_US && delta <= PPM_MAX_VALID_US)
            {
                // 有效通道数据
                if (sample_index < PPM_CHANNEL_NUM)
                {
                    temp_buf[sample_index++] = (uint16_t)delta;
                }
                
                // 如果收满通道数，则完成一帧
                if (sample_index >= PPM_CHANNEL_NUM)
                {
                    // 复制到全局缓冲区
                    for (uint8_t i = 0; i < PPM_CHANNEL_NUM; i++)
                    {
                        PPM_Databuf[i] = temp_buf[i];
                    }
                    
                    if (PPM_Databuf[2] > 880)// 通过第三通道判断遥控器是否有，避免误触发
                    {
                        ppm_frame_ready = 1;
                    }
                    else
                    {
                        ppm_frame_ready = 0;
                    }
                    
                    decoding_active = 0; // 等待下一帧开始
                }
            }
            else if (delta >= PPM_FRAME_END_US)
            {
                // 帧结束标志（长脉冲），重置索引，继续等待下一通道数据
                sample_index = 0;
                // 保持 decoding_active = 1，只重置索引
            }
            else
            {
                // 无效脉宽，放弃本次帧
                decoding_active = 0;
                sample_index = 0;
            }
        }
        else
        {
            // 未激活解码：检测帧起始（大于2500us的同步头）
            if (delta >= PPM_FRAME_START_US)
            {
                decoding_active = 1;
                sample_index = 0;
            }
        }
    }
}

#endif