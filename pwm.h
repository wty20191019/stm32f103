#ifndef __PWM_H
#define __PWM_H
#include "include.h" 

// 请根据实际时钟定义以下宏
#define PWM_TIM3_PSC  71       // 预分频，72MHz / (71+1) = 1MHz
#define PWM_TIM3_ARR  19999    // 自动重装，20ms周期 

void PWM_Init(void);
void PWM_Set(uint16_t pwm1, uint16_t pwm2, uint16_t pwm3, uint16_t pwm4);

#endif /* __PWM_H */