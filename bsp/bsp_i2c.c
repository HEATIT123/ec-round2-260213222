/**
  ******************************************************************************
  * @file    bsp_i2c.c
  * @brief   I2C1 底层驱动实现（寄存器级，400kHz）
  *
  * STM32F103 I2C1 位于 PB6(SCL) / PB7(SDA)，复用开漏输出。
  * 时钟源为 PCLK1（本工程为 36MHz）。
  ******************************************************************************
  */
#include "bsp_i2c.h"
#include "stm32f1xx_hal.h"

/* 寄存器位定义由 CMSIS 头文件提供（I2C_CR1_PE / I2C_SR1_SB 等），此处不再重复定义 */

#define I2C_TIMEOUT       100000u

/* -------------------------------------------------------------------------- */
/* 私有函数                                                                   */
/* -------------------------------------------------------------------------- */

static uint8_t i2c_wait_flag(volatile uint32_t *reg, uint32_t flag, uint32_t timeout)
{
    while ((*reg & flag) == 0u)
    {
        if (timeout-- == 0u)
        {
            return 1u;
        }
    }

    return 0u;
}

static void i2c_clear_af(void)
{
    I2C1->SR1 &= (uint16_t)(~I2C_SR1_AF);
}

/**
  * @brief 产生起始条件并发送 7 位地址
  * @return 0 成功；1 失败
  */
static uint8_t i2c_start_addr(uint8_t addr7, uint8_t read)
{
    I2C1->CR1 |= I2C_CR1_START;

    if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_SB, I2C_TIMEOUT) != 0u)
    {
        return 1u;
    }

    I2C1->DR = (uint16_t)((uint16_t)(addr7 << 1) | (read != 0u ? 1u : 0u));

    if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_ADDR, I2C_TIMEOUT) != 0u)
    {
        if ((I2C1->SR1 & I2C_SR1_AF) != 0u)
        {
            i2c_clear_af();
            I2C1->CR1 |= I2C_CR1_STOP;
        }

        return 1u;
    }

    /* 读 SR1 再读 SR2 清除 ADDR */
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    return 0u;
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

void bsp_i2c1_init(void)
{
    uint32_t pclk1;
    uint32_t ccr;
    uint32_t trise;

    /* ---- 时钟使能 ---- */
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    /* ---- PB6 / PB7 复用开漏，50MHz ----
     * CRL 每 4 位一组：MODE[1:0] + CNF[1:0]
     * 复用开漏 50MHz -> CNF = 11, MODE = 11 -> 0xF
     */
    GPIOB->CRL &= (uint32_t)~((0xFu << (BSP_I2C_SCL_PIN * 4u)) | (0xFu << (BSP_I2C_SDA_PIN * 4u)));
    GPIOB->CRL |= (uint32_t)((0xFu << (BSP_I2C_SCL_PIN * 4u)) | (0xFu << (BSP_I2C_SDA_PIN * 4u)));

    /* ---- 软件复位 I2C1 ---- */
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= (uint16_t)(~I2C_CR1_SWRST);

    /* ---- 计算分频：快速模式 400kHz，占空比 2:1 ---- */
    pclk1 = HAL_RCC_GetPCLK1Freq();

    /* CCR = PCLK1 / (3 * 400k) */
    ccr = pclk1 / (3u * BSP_I2C_SPEED_HZ);
    if (ccr < 1u)
    {
        ccr = 1u;
    }

    /* TRISE: 快速模式 300ns */
    trise = (pclk1 / 1000000u) * 300u / 1000u + 1u;

    I2C1->CR2   = (uint16_t)(pclk1 / 1000000u);   /* FREQ = PCLK1 MHz */
    I2C1->CCR   = (uint16_t)(ccr | 0x8000u);      /* F/S = 1，DUTY = 0（2:1） */
    I2C1->TRISE = (uint16_t)trise;

    /* ---- 使能 ---- */
    I2C1->CR1 |= I2C_CR1_PE;
    I2C1->CR1 |= I2C_CR1_ACK;
}

uint8_t bsp_i2c1_probe(uint8_t addr7)
{
    uint8_t rc;

    rc = i2c_start_addr(addr7, 0u);

    I2C1->CR1 |= I2C_CR1_STOP;

    return rc;
}

uint8_t bsp_i2c1_write(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if (i2c_start_addr(addr7, 0u) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 1u;
    }

    /* 寄存器地址 */
    if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_TXE, I2C_TIMEOUT) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 2u;
    }
    I2C1->DR = reg;

    for (i = 0u; i < len; i++)
    {
        if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_TXE, I2C_TIMEOUT) != 0u)
        {
            I2C1->CR1 |= I2C_CR1_STOP;
            return 3u;
        }
        I2C1->DR = buf[i];
    }

    if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_BTF, I2C_TIMEOUT) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 4u;
    }

    I2C1->CR1 |= I2C_CR1_STOP;

    return 0u;
}

uint8_t bsp_i2c1_read(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if ((buf == 0) || (len == 0u))
    {
        return 9u;
    }

    /* ---- 写寄存器地址 ---- */
    if (i2c_start_addr(addr7, 0u) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 1u;
    }

    if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_TXE, I2C_TIMEOUT) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 2u;
    }
    I2C1->DR = reg;

    if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_BTF, I2C_TIMEOUT) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 3u;
    }

    /* ---- 重复起始，读模式 ---- */
    if (i2c_start_addr(addr7, 1u) != 0u)
    {
        I2C1->CR1 |= I2C_CR1_STOP;
        return 4u;
    }

    /* 多于 1 字节时先置 ACK，读最后一个字节前清 ACK */
    if (len > 1u)
    {
        I2C1->CR1 |= I2C_CR1_ACK;
    }

    for (i = 0u; i < len; i++)
    {
        if (i == (uint16_t)(len - 1u))
        {
            I2C1->CR1 &= (uint16_t)(~I2C_CR1_ACK);
            I2C1->CR1 |= I2C_CR1_STOP;
        }

        if (i2c_wait_flag(&I2C1->SR1, I2C_SR1_RXNE, I2C_TIMEOUT) != 0u)
        {
            I2C1->CR1 |= I2C_CR1_STOP;
            return 5u;
        }

        buf[i] = (uint8_t)I2C1->DR;
    }

    I2C1->CR1 |= I2C_CR1_ACK;

    return 0u;
}
