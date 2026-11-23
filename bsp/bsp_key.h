/**
  ******************************************************************************
  * @file    bsp_key.h
  * @brief   板载按键驱动（PA4，低电平有效，内部上拉）
  ******************************************************************************
  */
#ifndef BSP_KEY_H
#define BSP_KEY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief 初始化按键引脚
  */
void bsp_key_init(void);

/**
  * @brief 轮询按键，检测"按下"事件（带软件消抖）
  *
  * 需要在主循环中周期性调用（建议 5~20ms 一次）。
  *
  * @retval 1 本次轮询检测到一次有效按下
  * @retval 0 无事件
  */
uint8_t bsp_key_pressed(void);

/**
  * @brief 读取按键原始电平
  * @retval 1 按下 / 0 松开
  */
uint8_t bsp_key_raw(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_KEY_H */
