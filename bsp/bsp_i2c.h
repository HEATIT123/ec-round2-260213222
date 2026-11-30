/**
  ******************************************************************************
  * @file    bsp_i2c.h
  * @brief   I2C1 底层驱动（寄存器级实现，400kHz，PB6=SCL / PB7=SDA）
  *
  * 采用寄存器级初始化而非 HAL，与本项目其它 BSP 保持一致，
  * 避免与 CubeMX 生成的初始化代码互相覆盖。
  ******************************************************************************
  */
#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** I2C1 引脚：PB6 = SCL，PB7 = SDA */
#define BSP_I2C_SCL_PIN   6u
#define BSP_I2C_SDA_PIN   7u

/** 总线速率（Hz） */
#define BSP_I2C_SPEED_HZ  400000u

/**
  * @brief 初始化 I2C1（400kHz 快速模式）
  */
void bsp_i2c1_init(void);

/**
  * @brief 探测某个 7 位地址是否有器件应答
  * @return 0 有应答；1 无应答
  */
uint8_t bsp_i2c1_probe(uint8_t addr7);

/**
  * @brief 写寄存器：先写寄存器地址，再写 len 字节数据
  * @return 0 成功；非 0 失败（超时/NACK）
  */
uint8_t bsp_i2c1_write(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len);

/**
  * @brief 读寄存器：先写寄存器地址，再重复起始读 len 字节
  * @return 0 成功；非 0 失败
  */
uint8_t bsp_i2c1_read(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
