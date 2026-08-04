#ifndef __MOTOR_H
#define __MOTOR_H

#include "include.h" 

/*
 * TB6612 电机驱动配置 (STM32F103C8T6)
 * 
 * 引脚分配:
 *   PA6  -> TIM3_CH1 -> PWMA (电机A PWM)
 *   PA7  -> TIM3_CH2 -> PWMB (电机B PWM)
 *   PA1  -> AIN1     -> 电机A方向1
 *   PA2  -> AIN2     -> 电机A方向2
 *   PA3  -> BIN1     -> 电机B方向1
 *   PA4  -> BIN2     -> 电机B方向2
 * 
 * 注意: PWM值范围 0-19999 (由TIM3 ARR决定)
 */


void Motor_Init(void);

void Motor_SetBoth(int16_t speedA, int16_t speedB);

#endif
