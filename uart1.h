#ifndef __DMA_UART1_H
#define __DMA_UART1_H

#include "include.h"


/* 缓冲区大小 */
#define UART1_RX_DMA_BUF_SIZE      256U
#define UART1_PRINTF_BUF_SIZE      256U

/* 初始化USART1的DMA功能（波特率可配置） */
void DMA_USART1_Init(uint32_t baudrate);

/* 通过DMA发送指定长度的数据（阻塞） */
void DMA_USART1_Send(const uint8_t *data, uint16_t len);

/* 通过DMA发送字符串 */
void DMA_USART1_SendString(const char *str);

/* 串口格式化输出（类似printf） */
void Serial1_Printf(char *format, ...);

/* 从DMA接收缓冲区读取数据（非阻塞，返回实际读取字节数） */
uint16_t DMA_USART1_Read(uint8_t *out, uint16_t maxLen);

#endif /* __DMA_UART1_H */
