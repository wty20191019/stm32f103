#include "uart1.h"
#include <stdarg.h>
#include <string.h>

/* 接收环形缓冲区 */
static uint8_t rx_buffer[UART1_RX_DMA_BUF_SIZE];
static volatile uint16_t rx_head = 0; // 生产者（中断）写入位置
static volatile uint16_t rx_tail = 0; // 消费者（应用）读取位置

/* 内部函数声明 */
static void USART1_GPIO_Config(void);
static void USART1_Config(uint32_t baudrate);
static void USART1_NVIC_Config(void); // 独立的中断配置函数

/* 初始化 USART1（无 DMA） */
void DMA_USART1_Init(uint32_t baudrate)
{
    USART1_GPIO_Config();
    USART1_Config(baudrate);
    USART1_NVIC_Config(); // 配置中断优先级

    /* 使能接收中断（RXNE） */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
}

/* GPIO 配置：PA9 TX, PA10 RX */
static void USART1_GPIO_Config(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);

    /* TX: PA9 复用推挽输出 */
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* RX: PA10 浮空输入 */
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);
}

/* USART1 配置 */
static void USART1_Config(uint32_t baudrate)
{
    USART_InitTypeDef usart;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    usart.USART_BaudRate = baudrate;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &usart);

    USART_Cmd(USART1, ENABLE);
}

/* ---------- 独立的中断优先级配置函数 ---------- */
static void USART1_NVIC_Config(void)
{
    NVIC_InitTypeDef nvic;

    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}

/* USART1 中断服务函数（接收中断） */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);

        uint8_t data = USART_ReceiveData(USART1);

        /* 将数据存入环形缓冲区（若未满） */
        uint16_t next = (rx_head + 1) % UART1_RX_DMA_BUF_SIZE;
        if (next != rx_tail)   // 缓冲区未满
        {
            rx_buffer[rx_head] = data;
            rx_head = next;
        }
        /* 若缓冲区满则丢弃该字节（可添加溢出计数） */
    }
}

/* 通过轮询发送指定长度数据（阻塞） */
void DMA_USART1_Send(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        /* 等待发送数据寄存器为空 */
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) ;
        USART_SendData(USART1, data[i]);
    }
    /* 等待最后一次发送完成（可选） */
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) ;
}

/* 发送字符串 */
void DMA_USART1_SendString(const char *str)
{
    DMA_USART1_Send((const uint8_t *)str, strlen(str));
}


void USART1_SendInt(int value)
{
    char buffer[12]; // 足够存放 int32 最大值 + 符号 + 终止符
    int i = 0;
    uint8_t negative = 0;

    // 处理负数
    if (value < 0) {
        negative = 1;
        value = -value; // 注意：INT_MIN 取反会溢出，但本函数假定输入在合理范围内
    }

    // 逐位提取（逆序）
    do {
        buffer[i++] = '0' + (value % 10);
        value /= 10;
    } while (value > 0);

    // 添加负号
    if (negative) {
        buffer[i++] = '-';
    }

    // 反转字符串为正序
    int start = 0, end = i - 1;
    while (start < end) {
        char temp = buffer[start];
        buffer[start] = buffer[end];
        buffer[end] = temp;
        start++;
        end--;
    }

    buffer[i] = '\0'; // 字符串结束

    DMA_USART1_SendString(buffer);
}

/* 从接收缓冲区读取数据（非阻塞） */
uint16_t DMA_USART1_Read(uint8_t *out, uint16_t maxLen)
{
    uint16_t cnt = 0;

    while (cnt < maxLen && rx_tail != rx_head)
    {
        out[cnt++] = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % UART1_RX_DMA_BUF_SIZE;
    }

    return cnt;
}