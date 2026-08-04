#include "Motor.h"
#include <pwm.h>


/* ---------- 引脚宏定义 ---------- */

/* 电机A方向控制: PA1(AIN1), PA2(AIN2) */
#define MOTOR_A_IN1_PORT    GPIOA
#define MOTOR_A_IN1_PIN     GPIO_Pin_1
#define MOTOR_A_IN2_PORT    GPIOA
#define MOTOR_A_IN2_PIN     GPIO_Pin_2

/* 电机B方向控制: PA3(BIN1), PA4(BIN2) */
#define MOTOR_B_IN1_PORT    GPIOA
#define MOTOR_B_IN1_PIN     GPIO_Pin_3
#define MOTOR_B_IN2_PORT    GPIOA
#define MOTOR_B_IN2_PIN     GPIO_Pin_4

/* TB6612 使能引脚: PA5(STBY) */
#define MOTOR_STBY_PORT     GPIOA
#define MOTOR_STBY_PIN      GPIO_Pin_5

/* PWM 最大值 */
#define PWM_MAX             19999

/* ---------- 初始化 ---------- */

void Motor_Init(void)
{
    
    PWM_Init();
    
    /* 开启 GPIOA 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    /* PA1, PA2: 电机A方向控制 */
    GPIO_InitStructure.GPIO_Pin = MOTOR_A_IN1_PIN | MOTOR_A_IN2_PIN;
    GPIO_Init(MOTOR_A_IN1_PORT, &GPIO_InitStructure);

    /* PA3, PA4: 电机B方向控制 */
    GPIO_InitStructure.GPIO_Pin = MOTOR_B_IN1_PIN | MOTOR_B_IN2_PIN;
    GPIO_Init(MOTOR_B_IN1_PORT, &GPIO_InitStructure);

    /* PA5: STBY 使能 */
    GPIO_InitStructure.GPIO_Pin = MOTOR_STBY_PIN;
    GPIO_Init(MOTOR_STBY_PORT, &GPIO_InitStructure);

    /* 默认状态: 方向引脚全低, STBY使能 */
    GPIO_ResetBits(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN);
    GPIO_ResetBits(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN);
    GPIO_ResetBits(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN);
    GPIO_ResetBits(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN);
    GPIO_SetBits(MOTOR_STBY_PORT, MOTOR_STBY_PIN);   /* STBY高电平使能 */
}

/* ---------- 电机A控制 ---------- */

void MotorA_SetSpeed(int16_t speed)
{
    if (speed > PWM_MAX)  speed = PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    if (speed > 0)
    {
        /* 正转: AIN1=1, AIN2=0 */
        GPIO_SetBits(MOTOR_A_IN1_PORT,   MOTOR_A_IN1_PIN);
        GPIO_ResetBits(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN);
        TIM_SetCompare1(TIM3, (uint16_t)speed);
    }
    else if (speed < 0)
    {
        /* 反转: AIN1=0, AIN2=1 */
        GPIO_ResetBits(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN);
        GPIO_SetBits(MOTOR_A_IN2_PORT,   MOTOR_A_IN2_PIN);
        TIM_SetCompare1(TIM3, (uint16_t)(-speed));
    }
    else /* speed == 0 */
    {
        /* 刹车: AIN1=1, AIN2=1 */
        GPIO_SetBits(MOTOR_A_IN1_PORT, MOTOR_A_IN1_PIN);
        GPIO_SetBits(MOTOR_A_IN2_PORT, MOTOR_A_IN2_PIN);
        TIM_SetCompare1(TIM3, 0);
    }
}

/* ---------- 电机B控制 ---------- */

void MotorB_SetSpeed(int16_t speed)
{
    if (speed > PWM_MAX)  speed = PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    if (speed > 0)
    {
        /* 正转: BIN1=1, BIN2=0 */
        GPIO_SetBits(MOTOR_B_IN1_PORT,   MOTOR_B_IN1_PIN);
        GPIO_ResetBits(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN);
        TIM_SetCompare2(TIM3, (uint16_t)speed);
    }
    else if (speed < 0)
    {
        /* 反转: BIN1=0, BIN2=1 */
        GPIO_ResetBits(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN);
        GPIO_SetBits(MOTOR_B_IN2_PORT,   MOTOR_B_IN2_PIN);
        TIM_SetCompare2(TIM3, (uint16_t)(-speed));
    }
    else /* speed == 0 */
    {
        /* 刹车: BIN1=1, BIN2=1 */
        GPIO_SetBits(MOTOR_B_IN1_PORT, MOTOR_B_IN1_PIN);
        GPIO_SetBits(MOTOR_B_IN2_PORT, MOTOR_B_IN2_PIN);
        TIM_SetCompare2(TIM3, 0);
    }
}

/* ---------- 组合控制 ---------- */

void Motor_SetBoth(int16_t speedA, int16_t speedB)
{
    MotorA_SetSpeed(speedA);
    MotorB_SetSpeed(speedB);
}

void Motor_StopAll(void)
{
    MotorA_SetSpeed(0);
    MotorB_SetSpeed(0);
}

