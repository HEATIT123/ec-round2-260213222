/**
  ******************************************************************************
  * @file    bsp_uart.h
  * @brief   调试串口驱动（USART1，PA9=TX / PA10=RX，115200 8N1）
  *
  * 考核要求：1 路 USART，115200 8N1，用于调试打印。
  * 本模块同时提供 printf 重定向（__io_putchar）。
  ******************************************************************************
  */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 调试串口波特率 */
#define BSP_UART_BAUDRATE 115200u

/** 单字节发送超时（ms）——超时即丢弃，绝不阻塞主逻辑 */
#define BSP_UART_TX_TIMEOUT_MS 2u

/**
  * @brief 初始化调试串口
  */
void bsp_uart_init(void);

/**
  * @brief 发送一个字节（阻塞直到发送完成）
  */
void bsp_uart_putc(uint8_t ch);

/**
  * @brief 发送字符串
  */
void bsp_uart_puts(const char *str);

/**
  * @brief 发送无符号十进制整数（不依赖 printf/newlib）
  */
void bsp_uart_put_u32(uint32_t value);

/**
  * @brief 发送有符号十进制整数
  */
void bsp_uart_put_i32(int32_t value);

/**
  * @brief 非阻塞接收一个字节
  * @return 0~255 收到的字节；-1 表示当前没有数据
  */
int16_t bsp_uart_getc(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
