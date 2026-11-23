/**
  ******************************************************************************
  * @file    bsp_uart.c
  * @brief   调试串口驱动实现（寄存器级，不依赖 HAL_UART 模块）
  ******************************************************************************
  */
#include "bsp_uart.h"
#include "stm32f1xx_hal.h"

void bsp_uart_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t pclk2;

    /* ---- 1. 时钟 ---- */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* ---- 2. PA9 = TX（复用推挽 50MHz） ---- */
    gpio.Pin   = GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* ---- 3. PA10 = RX（浮空输入） ---- */
    gpio.Pin  = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* ---- 4. 波特率：16 倍过采样下 BRR = PCLK2 / baud ---- */
    pclk2 = HAL_RCC_GetPCLK2Freq();
    USART1->BRR = (uint16_t)((pclk2 + (BSP_UART_BAUDRATE / 2u)) / BSP_UART_BAUDRATE);

    /* ---- 5. 使能串口：发送 + 接收 ---- */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

/** 发送保护计数（纯计数，不依赖 HAL_GetTick —— 本板 tick 不递增） */
#define UART_TX_GUARD   200000u

void bsp_uart_putc(uint8_t ch)
{
    uint32_t guard = UART_TX_GUARD;

    /*
     * 等发送寄存器空。
     *
     * 注意：不能用 HAL_GetTick() 做超时 —— 本板实测 tick 不递增，
     * 那样等于没有超时保护，一旦 TXE 不置位就会死循环。
     * 这里改用纯计数，保证任何情况下都能退出。
     */
    while (((USART1->SR & USART_SR_TXE) == 0u) && (guard > 0u))
    {
        guard--;
    }

    if (guard == 0u)
    {
        return;   /* 串口异常：直接丢弃本字节，绝不阻塞主逻辑 */
    }

    USART1->DR = ch;

    /*
     * 不等待 TC 完成 —— 调试输出不需要保证最后一个字节已在线上发完，
     * 而且等待 TC 同样可能因外设异常而卡住。
     */
}

void bsp_uart_puts(const char *str)
{
    if (str == 0)
    {
        return;
    }

    while (*str != '\0')
    {
        bsp_uart_putc((uint8_t)*str);
        str++;
    }
}

void bsp_uart_put_u32(uint32_t value)
{
    char     buf[11];   /* 最大 10 位十进制 + 结束符 */
    uint32_t i = 0u;

    if (value == 0u)
    {
        bsp_uart_putc((uint8_t)'0');
        return;
    }

    while ((value > 0u) && (i < (uint32_t)(sizeof(buf) - 1u)))
    {
        buf[i] = (char)('0' + (value % 10u));
        value /= 10u;
        i++;
    }

    while (i > 0u)
    {
        i--;
        bsp_uart_putc((uint8_t)buf[i]);
    }
}

void bsp_uart_put_i32(int32_t value)
{
    if (value < 0)
    {
        bsp_uart_putc((uint8_t)'-');
        bsp_uart_put_u32((uint32_t)(-value));
    }
    else
    {
        bsp_uart_put_u32((uint32_t)value);
    }
}

int16_t bsp_uart_getc(void)
{
    if ((USART1->SR & USART_SR_RXNE) != 0u)
    {
        return (int16_t)(USART1->DR & 0xFFu);
    }

    return -1;
}

/**
  * @brief printf 重定向钩子
  *
  * CubeMX 生成的 syscalls.c 中 _write() 会调用本函数，
  * 因此直接使用 printf 即可通过串口输出。
  */
int __io_putchar(int ch)
{
    bsp_uart_putc((uint8_t)ch);
    return ch;
}
