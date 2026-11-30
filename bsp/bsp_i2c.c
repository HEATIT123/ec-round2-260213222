/**
  ******************************************************************************
  * @file    bsp_i2c.c
  * @brief   I2C 软件模拟实现（GPIO 位操作，PB6=SCL / PB7=SDA）
  *
  * 为什么改成软件模拟：
  *   硬件 I2C 外设在"重复起始 + 单字节读"等边界时序上容易出错，
  *   实测探测能收到 ACK 但读 WHO_AM_I 失败。
  *   软件模拟逐位可控、行为确定，调试直观。
  *
  * 速率：约 100~150kHz（半周期约 3us），14 字节读约 1.5ms，
  *       在 50Hz 采样下完全够用。
  *
  * 电气：PB6/PB7 配置为【开漏输出】，写 1 释放总线，由上拉电阻拉高；
  *       读取时直接读 IDR。
  ******************************************************************************
  */
#include "bsp_i2c.h"
#include "stm32f1xx.h"

/* -------------------------------------------------------------------------- */
/* 引脚操作宏                                                                 */
/* -------------------------------------------------------------------------- */

#define SCL_HIGH()   do { GPIOB->BSRR = (1u << BSP_I2C_SCL_PIN); } while (0)
#define SCL_LOW()    do { GPIOB->BRR  = (1u << BSP_I2C_SCL_PIN); } while (0)
#define SDA_HIGH()   do { GPIOB->BSRR = (1u << BSP_I2C_SDA_PIN); } while (0)
#define SDA_LOW()    do { GPIOB->BRR  = (1u << BSP_I2C_SDA_PIN); } while (0)

#define SDA_READ()   ((GPIOB->IDR >> BSP_I2C_SDA_PIN) & 1u)

/* -------------------------------------------------------------------------- */
/* 延时                                                                       */
/* -------------------------------------------------------------------------- */

/**
  * @brief 半周期延时（约 3us @72MHz）
  */
static void i2c_delay(void)
{
    volatile uint32_t n = 24u;

    while (n > 0u)
    {
        n--;
    }
}

/* -------------------------------------------------------------------------- */
/* 基本时序                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 起始条件：SCL 高电平期间 SDA 由高变低
  */
static void i2c_start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    i2c_delay();

    SDA_LOW();
    i2c_delay();

    SCL_LOW();
    i2c_delay();
}

/**
  * @brief 停止条件：SCL 高电平期间 SDA 由低变高
  */
static void i2c_stop(void)
{
    SDA_LOW();
    i2c_delay();

    SCL_HIGH();
    i2c_delay();

    SDA_HIGH();
    i2c_delay();
}

/**
  * @brief 发送一个字节
  * @return 0 收到 ACK；1 收到 NACK
  */
static uint8_t i2c_write_byte(uint8_t byte)
{
    uint8_t i;
    uint8_t nack;

    for (i = 0u; i < 8u; i++)
    {
        if ((byte & 0x80u) != 0u)
        {
            SDA_HIGH();
        }
        else
        {
            SDA_LOW();
        }

        i2c_delay();
        SCL_HIGH();
        i2c_delay();
        SCL_LOW();
        i2c_delay();

        byte = (uint8_t)(byte << 1);
    }

    /* 第 9 个时钟：读 ACK */
    SDA_HIGH();
    i2c_delay();
    SCL_HIGH();
    i2c_delay();

    nack = SDA_READ();

    SCL_LOW();
    i2c_delay();

    return nack;
}

/**
  * @brief 读一个字节
  * @param ack 1 = 读完后回 ACK；0 = 回 NACK
  */
static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i;
    uint8_t byte = 0u;

    SDA_HIGH();

    for (i = 0u; i < 8u; i++)
    {
        i2c_delay();
        SCL_HIGH();
        i2c_delay();

        byte = (uint8_t)(byte << 1);
        if (SDA_READ() != 0u)
        {
            byte |= 1u;
        }

        SCL_LOW();
        i2c_delay();
    }

    /* 第 9 个时钟：主机回 ACK / NACK */
    if (ack != 0u)
    {
        SDA_LOW();
    }
    else
    {
        SDA_HIGH();
    }

    i2c_delay();
    SCL_HIGH();
    i2c_delay();
    SCL_LOW();
    i2c_delay();

    SDA_HIGH();

    return byte;
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

void bsp_i2c1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;

    /* PB6 / PB7 配置为【开漏输出 50MHz】
     * CRL 每 4 位：CNF[1:0] 在高 2 位、MODE[1:0] 在低 2 位
     * 开漏输出 50MHz -> CNF = 01, MODE = 11 -> 0b0111 = 0x7
     */
    GPIOB->CRL &= (uint32_t)~((0xFu << (BSP_I2C_SCL_PIN * 4u)) | (0xFu << (BSP_I2C_SDA_PIN * 4u)));
    GPIOB->CRL |= (uint32_t)((0x7u << (BSP_I2C_SCL_PIN * 4u)) | (0x7u << (BSP_I2C_SDA_PIN * 4u)));

    SCL_HIGH();
    SDA_HIGH();

    i2c_delay();
}

uint8_t bsp_i2c1_probe(uint8_t addr7)
{
    uint8_t nack;

    i2c_start();
    nack = i2c_write_byte((uint8_t)(addr7 << 1));
    i2c_stop();

    return (nack != 0u) ? 1u : 0u;
}

uint8_t bsp_i2c1_write(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if ((len > 0u) && (buf == 0))
    {
        return 9u;
    }

    i2c_start();

    if (i2c_write_byte((uint8_t)(addr7 << 1)) != 0u)
    {
        i2c_stop();
        return 1u;
    }

    if (i2c_write_byte(reg) != 0u)
    {
        i2c_stop();
        return 2u;
    }

    for (i = 0u; i < len; i++)
    {
        if (i2c_write_byte(buf[i]) != 0u)
        {
            i2c_stop();
            return 3u;
        }
    }

    i2c_stop();

    return 0u;
}

uint8_t bsp_i2c1_read(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if ((buf == 0) || (len == 0u))
    {
        return 9u;
    }

    /* 1) 写寄存器地址 */
    i2c_start();

    if (i2c_write_byte((uint8_t)(addr7 << 1)) != 0u)
    {
        i2c_stop();
        return 1u;
    }

    if (i2c_write_byte(reg) != 0u)
    {
        i2c_stop();
        return 2u;
    }

    /* 2) 重复起始，切读模式 */
    i2c_start();

    if (i2c_write_byte((uint8_t)((addr7 << 1) | 1u)) != 0u)
    {
        i2c_stop();
        return 3u;
    }

    /* 3) 连续读，最后一个字节回 NACK */
    for (i = 0u; i < len; i++)
    {
        buf[i] = i2c_read_byte((i == (uint16_t)(len - 1u)) ? 0u : 1u);
    }

    i2c_stop();

    return 0u;
}
