#include "systick_delay.h"
#include "include.h"

static __IO uint32_t g_system_tick = 0; // 保留，但未使用（可删除）

/**
 * @brief  初始化板级硬件（时钟、SysTick）
 */
void board_init(void)
{
    SystemInit(); // 初始化系统时钟（默认 HSE 72MHz）

    /* 设置向量表偏移（Flash 启动） */
    NVIC_SetVectorTable(NVIC_VectTab_FLASH, 0x0);

    /* 配置 SysTick：时钟源 = HCLK，重装值 = 0xFFFFFF（最大），使能但不产生中断 */
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK);
    SysTick->LOAD = 0xFFFFFF; // 24 位最大值
    SysTick->VAL  = 0; // 清零计数器
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk; // 使能 SysTick
}

/**
 * @brief  微秒级延时（基于 SysTick 差值）
 * @param  _us : 要延时的微秒数
 */
void systick_delay_us(uint32_t _us)
{
    uint32_t ticks;
    uint32_t told, tnow, tcnt = 0;

    // 计算需要的时钟数 = 微秒数 * (系统时钟频率 / 1MHz)
    ticks = _us * (SystemCoreClock / 1000000);

    // 获取当前 SysTick 计数值
    told = SysTick->VAL;

    while (1)
    {
        tnow = SysTick->VAL;

        if (tnow != told)
        {
            if (tnow < told)
                tcnt += told - tnow;
            else
                tcnt += SysTick->LOAD - tnow + told;

            told = tnow;

            if (tcnt >= ticks)
                break;
        }
    }
}

/**
 * @brief  毫秒级延时（调用微秒延时实现）
 */
void systick_delay_ms(uint32_t _ms)
{
    systick_delay_us(_ms * 1000);
}

void systick_delay_1ms(uint32_t ms)
{
    systick_delay_us(ms * 1000);
}

void systick_delay_1us(uint32_t us)
{
    systick_delay_us(us);
}