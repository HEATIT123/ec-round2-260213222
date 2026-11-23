/**
  ******************************************************************************
  * @file    bsp_key.c
  * @brief   板载按键驱动实现
  *
  * 消抖方式：连续多次采样确认，**不使用 HAL_GetTick()**。
  *
  * 原因：本板实测 HAL_GetTick() 不递增（SysTick 未正常计数），
  *       若用时间戳做消抖，"按下"事件永远无法确认，表现为"按键没反应"。
  *       改为"连续 N 次采样为低才认为按下"，只依赖轮询频率，不依赖任何定时器。
  ******************************************************************************
  */
#include "bsp_key.h"
#include "stm32f1xx_hal.h"

/** 按键引脚 */
#define KEY_GPIO_PORT   GPIOA
#define KEY_GPIO_PIN    GPIO_PIN_4

/** 连续多少次采样为低才确认按下（主循环约 1~10ms 一次 -> 约 5~50ms 消抖） */
#define KEY_CONFIRM_COUNT  5u

static uint8_t s_low_count = 0u;   /**< 连续低电平计数 */
static uint8_t s_reported  = 0u;   /**< 本次按下是否已上报 */

void bsp_key_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA4 上拉输入：松开为高，按下为低 */
    gpio.Pin  = KEY_GPIO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KEY_GPIO_PORT, &gpio);

    s_low_count = 0u;
    s_reported  = 0u;
}

uint8_t bsp_key_raw(void)
{
    return (HAL_GPIO_ReadPin(KEY_GPIO_PORT, KEY_GPIO_PIN) == GPIO_PIN_RESET) ? 1u : 0u;
}

uint8_t bsp_key_pressed(void)
{
    if (bsp_key_raw() != 0u)
    {
        /* 采集到低电平，累计 */
        if (s_low_count < KEY_CONFIRM_COUNT)
        {
            s_low_count++;
        }

        /* 连续确认次数达标且尚未上报 -> 上报一次 */
        if ((s_low_count >= KEY_CONFIRM_COUNT) && (s_reported == 0u))
        {
            s_reported = 1u;
            return 1u;
        }
    }
    else
    {
        /* 松开：清零计数，允许下次再次上报 */
        s_low_count = 0u;
        s_reported  = 0u;
    }

    return 0u;
}
