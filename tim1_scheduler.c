#include "tim1_scheduler.h"
#include "include.h"


typedef struct {
    TaskFunc func;
    uint32_t period;
    uint32_t next_run;
    uint8_t priority;
} Task_t;

static Task_t tasks[MAX_TASKS];
static uint8_t task_count = 0;
static volatile uint32_t tim1_tick = 0;

/* TIM1时钟频率计算（挂载在APB2上） */
static uint32_t TIM1_GetClockHz(void)
{
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);

    if ((RCC->CFGR & RCC_CFGR_PPRE2) == RCC_CFGR_PPRE2_DIV1) {
        return clocks.PCLK2_Frequency;          // APB2不分频
    }
    return (clocks.PCLK2_Frequency * 2U);       // APB2分频时定时器时钟加倍
}



void SCH_Init(void)
{
    TIM_TimeBaseInitTypeDef tim_base;
    uint32_t tim_clk_hz;
    uint16_t prescaler;

    for (uint32_t i = 0; i < MAX_TASKS; i++) {
        tasks[i].func = 0;
        tasks[i].period = 0;
        tasks[i].next_run = 0;
        tasks[i].priority = PRIORITY_MAX;
    }

    task_count = 0;
    tim1_tick = 0;

    /* 使能TIM1时钟（APB2总线） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_Cmd(TIM1, DISABLE);
    TIM_DeInit(TIM1);

    /* 计算预分频，使计数频率为1MHz */
    tim_clk_hz = TIM1_GetClockHz();
    prescaler = (uint16_t)((tim_clk_hz / 1000000U) - 1U);

    tim_base.TIM_Prescaler = prescaler;
    tim_base.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base.TIM_Period = 1000U - 1U; // 1ms中断
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    tim_base.TIM_RepetitionCounter = 0U; // TIM1支持重复计数器
    TIM_TimeBaseInit(TIM1, &tim_base);

    TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    TIM_Cmd(TIM1, ENABLE);
}

void SCH_AddTask(TaskFunc func, uint32_t period, uint8_t priority)
{
    if ((task_count < MAX_TASKS) && (func != 0) && (period > 0U)) {
        if (priority > PRIORITY_MAX) {
            priority = PRIORITY_MAX;
        }

        tasks[task_count].func = func;
        tasks[task_count].period = period;
        tasks[task_count].next_run = tim1_tick + period;
        tasks[task_count].priority = priority;
        task_count++;
    }
}

void SCH_Tick(void)
{
    tim1_tick++;
}

uint32_t SCH_GetTick(void)
{
    return tim1_tick;
}

void SCH_Dispatch(void)
{
    static uint32_t last_check = 0U;
    uint32_t current_tick = tim1_tick;

    if (current_tick == last_check) {
        return;
    }
    last_check = current_tick;

    for (uint32_t prio = PRIORITY_HIGH; prio <= PRIORITY_MAX; prio++) {
        for (uint32_t i = 0; i < task_count; i++) {
            if ((tasks[i].priority == prio) && (tasks[i].func != 0)) {
                if ((int32_t)(current_tick - tasks[i].next_run) >= 0) {
                    tasks[i].next_run += tasks[i].period;

                    if ((int32_t)(current_tick - tasks[i].next_run) >= 0) {
                        tasks[i].next_run = current_tick + tasks[i].period;
                    }

                    tasks[i].func();
                }
            }
        }
    }
}

void SCH_Delay(uint32_t ms)
{
    uint32_t start_tick = tim1_tick;

    while ((tim1_tick - start_tick) < ms) {
        //__WFI();
    }
}

/* TIM1更新中断服务函数 */
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET) {
        SCH_Tick();
        SCH_Dispatch();
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}

