/**
  ******************************************************************************
  * @file    bsp_led.c
  * @brief   LED 驱动实现
  *
  * 说明：
  *   野火 EBF C4B 核心板的板载 LED 并非接在 PC13（那是蓝药丸的接法），
  *   不同批次的板子可能把 R/G/B 三个灯接到 PB12/PB13/PB14 等引脚上。
  *
  *   本驱动同时写 PC13 与一组"候选 LED 引脚"（PB12/PB13/PB14），
  *   所有引脚统一遵循 LED_ACTIVE_LOW 的极性约定。
  *   确认实际接线后，把 BSP_LED_PROBE_MODE 改成 0，只保留真实引脚即可。
  ******************************************************************************
  */
#include "bsp_led.h"
#include "stm32f1xx_hal.h"

/** 1 = 同时驱动候选引脚（PB12/PB13/PB14），用于适配不同板子接线 */
#define BSP_LED_PROBE_MODE   1

/** 主 LED 引脚 */
#define LED_GPIO_PORT   GPIOC
#define LED_GPIO_PIN    GPIO_PIN_13

/**
  * LED 极性（对所有 LED 引脚统一生效）
  *   1 = 低电平点亮（共阳极：LED 阳极接 3.3V，阴极接 GPIO）
  *   0 = 高电平点亮（共阴极：LED 阳极接 GPIO，阴极接 GND）
  *
  * 实测：外接 LED 长脚接 B12、短脚接 GND，属于共阴极 -> 高电平点亮。
  */
#define LED_ACTIVE_LOW  0

#if (BSP_LED_PROBE_MODE != 0)
/** 候补 LED 引脚 */
#define LED_PROBE_PORT  GPIOB
#define LED_PROBE_PINS  (GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14)
#endif

/** 根据极性把"逻辑亮/灭"换算成引脚电平 */
#if (LED_ACTIVE_LOW != 0)
#  define LED_ON_LEVEL    GPIO_PIN_RESET
#  define LED_OFF_LEVEL   GPIO_PIN_SET
#else
#  define LED_ON_LEVEL    GPIO_PIN_SET
#  define LED_OFF_LEVEL   GPIO_PIN_RESET
#endif

void bsp_led_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* PC13 推挽输出 */
    gpio.Pin   = LED_GPIO_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_PORT, &gpio);

#if (BSP_LED_PROBE_MODE != 0)
    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin = LED_PROBE_PINS;
    HAL_GPIO_Init(LED_PROBE_PORT, &gpio);
#endif

    /* 初始化后统一熄灭（避免上电瞬间乱亮） */
    bsp_led_off();
}

void bsp_led_on(void)
{
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, LED_ON_LEVEL);

#if (BSP_LED_PROBE_MODE != 0)
    HAL_GPIO_WritePin(LED_PROBE_PORT, LED_PROBE_PINS, LED_ON_LEVEL);
#endif
}

void bsp_led_off(void)
{
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, LED_OFF_LEVEL);

#if (BSP_LED_PROBE_MODE != 0)
    HAL_GPIO_WritePin(LED_PROBE_PORT, LED_PROBE_PINS, LED_OFF_LEVEL);
#endif
}

void bsp_led_toggle(void)
{
    HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN);

#if (BSP_LED_PROBE_MODE != 0)
    HAL_GPIO_TogglePin(LED_PROBE_PORT, LED_PROBE_PINS);
#endif
}

uint8_t bsp_led_is_on(void)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(LED_GPIO_PORT, LED_GPIO_PIN);

#if (LED_ACTIVE_LOW != 0)
    return (state == GPIO_PIN_RESET) ? 1u : 0u;
#else
    return (state == GPIO_PIN_SET) ? 1u : 0u;
#endif
}
