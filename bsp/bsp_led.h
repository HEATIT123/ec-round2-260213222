/**
  ******************************************************************************
  * @file    bsp_led.h
  * @brief   板载 LED 驱动（PC13，低电平点亮）
  ******************************************************************************
  */
#ifndef BSP_LED_H
#define BSP_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief 初始化 LED 引脚
  */
void bsp_led_init(void);

/**
  * @brief 点亮 LED
  */
void bsp_led_on(void);

/**
  * @brief 熄灭 LED
  */
void bsp_led_off(void);

/**
  * @brief 翻转 LED
  */
void bsp_led_toggle(void);

/**
  * @brief 读取 LED 当前状态
  * @retval 1 点亮 / 0 熄灭
  */
uint8_t bsp_led_is_on(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LED_H */
