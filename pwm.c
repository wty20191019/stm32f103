#include "pwm.h"

void PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    // 使能 TIM3 时钟 (APB1) 和 GPIOA、GPIOB 时钟 (APB2)
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    // 配置 PA6 (CH1), PA7 (CH2), PB0 (CH3), PB1 (CH4) 为复用推挽输出
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 定时器基本配置
    TIM_TimeBaseStructure.TIM_Prescaler = PWM_TIM3_PSC; // 预分频
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = PWM_TIM3_ARR; // 自动重装值
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    // PWM 模式配置
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM3, &TIM_OCInitStructure); // CH1 - PA6
    TIM_OC2Init(TIM3, &TIM_OCInitStructure); // CH2 - PA7
    TIM_OC3Init(TIM3, &TIM_OCInitStructure); // CH3 - PB0
    TIM_OC4Init(TIM3, &TIM_OCInitStructure); // CH4 - PB1

    // 使能预装载
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    // 初始占空比 1000（对应 1ms 脉宽，需根据 ARR 调整）
//    TIM_SetCompare1(TIM3, 1000);
//    TIM_SetCompare2(TIM3, 1000);
//    TIM_SetCompare3(TIM3, 1000);
//    TIM_SetCompare4(TIM3, 1000);

    // 启动 TIM3
    TIM_Cmd(TIM3, ENABLE);
}

// 0-19999
void PWM_Set(const uint16_t pwm1, const uint16_t pwm2, const uint16_t pwm3, const uint16_t pwm4)
{
    TIM_SetCompare1(TIM3, pwm1);
    TIM_SetCompare2(TIM3, pwm2);
    TIM_SetCompare3(TIM3, pwm3);
    TIM_SetCompare4(TIM3, pwm4);
}