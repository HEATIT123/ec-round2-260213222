/**
  ******************************************************************************
  * @file    bsp_pwm.c
  * @brief   4 通道 50Hz 舵机 PWM 驱动实现
  *
  * 引脚分配（避开 PA1~PA3：实测这三个脚受板载电路影响，输出波形异常）：
  *
  *   通道 0 -> PA0  -> TIM2_CH1
  *   通道 1 -> PA6  -> TIM3_CH1
  *   通道 2 -> PA7  -> TIM3_CH2
  *   通道 3 -> PB0  -> TIM3_CH3
  *
  * 定时器配置：计数频率 2MHz（0.5us/tick），周期 20ms（ARR = 39999）
  -->
  * 因此脉宽分辨率 0.5us，优于考核要求的 1us。
  ******************************************************************************
  */
#include "bsp_pwm.h"
#include "stm32f1xx_hal.h"

/* -------------------------------------------------------------------------- */
/* 私有宏                                                                     */
/* -------------------------------------------------------------------------- */

/** 定时器计数频率：2MHz -> 1 tick = 0.5us */
#define PWM_TICK_HZ        2000000u

/** 一个 PWM 周期的 tick 数：2MHz / 50Hz = 40000 -> ARR = 39999 */
#define PWM_PERIOD_TICKS   (PWM_TICK_HZ / BSP_PWM_FREQ_HZ)

/** 1us 对应的 tick 数（2MHz 下为 2） */
#define PWM_TICKS_PER_US   (PWM_TICK_HZ / 1000000u)

/* -------------------------------------------------------------------------- */
/* 私有类型                                                                   */
/* -------------------------------------------------------------------------- */

/** 通道映射：用哪个定时器的第几个比较通道 */
typedef struct
{
    TIM_TypeDef *tim;      /**< 定时器外设 */
    uint8_t      ccr_index;/**< 0=CCR1 1=CCR2 2=CCR3 3=CCR4 */
    GPIO_TypeDef *port;    /**< 引脚端口 */
    uint8_t      pin;      /**< 引脚号 */
} pwm_ch_map_t;

/** 通道映射表（顺序即通道号） */
static const pwm_ch_map_t s_map[BSP_PWM_CH_COUNT] =
{
    { TIM2, 0u, GPIOA, 0u },   /* CH0 -> PA0  TIM2_CH1 */
    { TIM3, 0u, GPIOA, 6u },   /* CH1 -> PA6  TIM3_CH1 */
    { TIM3, 1u, GPIOA, 7u },   /* CH2 -> PA7  TIM3_CH2 */
    { TIM3, 2u, GPIOB, 0u },   /* CH3 -> PB0  TIM3_CH3 */
    { TIM3, 3u, GPIOB, 1u }    /* CH4 -> PB1  TIM3_CH4（腕部转向） */
};

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                   */
/* -------------------------------------------------------------------------- */

/** 各通道当前脉宽（us） */
static uint16_t s_pulse_us[BSP_PWM_CH_COUNT];

/** 各通道标定参数（默认线性 -90~+90 度 -> 500~2500us） */
static bsp_pwm_cal_t s_cal[BSP_PWM_CH_COUNT] =
{
    { BSP_PWM_PULSE_MIN_US, BSP_PWM_PULSE_MAX_US, BSP_PWM_ANGLE_MIN_D10, BSP_PWM_ANGLE_MAX_D10 },
    { BSP_PWM_PULSE_MIN_US, BSP_PWM_PULSE_MAX_US, BSP_PWM_ANGLE_MIN_D10, BSP_PWM_ANGLE_MAX_D10 },
    { BSP_PWM_PULSE_MIN_US, BSP_PWM_PULSE_MAX_US, BSP_PWM_ANGLE_MIN_D10, BSP_PWM_ANGLE_MAX_D10 },
    { BSP_PWM_PULSE_MIN_US, BSP_PWM_PULSE_MAX_US, BSP_PWM_ANGLE_MIN_D10, BSP_PWM_ANGLE_MAX_D10 },
    { BSP_PWM_PULSE_MIN_US, BSP_PWM_PULSE_MAX_US, BSP_PWM_ANGLE_MIN_D10, BSP_PWM_ANGLE_MAX_D10 }
};

/* -------------------------------------------------------------------------- */
/* 私有函数                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 求 APB1 定时器时钟频率
  *
  * STM32 的定时器时钟规则：APB 预分频不为 1 时，定时器时钟为 PCLK 的 2 倍。
  */
static uint32_t pwm_get_tim_clock_hz(void)
{
    uint32_t pclk1  = HAL_RCC_GetPCLK1Freq();
    uint32_t ppre1  = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;

    /* ppre1 >= 4 表示 APB1 被 2/4/8/16 分频，此时定时器时钟 x2 */
    if (ppre1 >= 4u)
    {
        return pclk1 * 2u;
    }

    return pclk1;
}

/**
  * @brief 把某个引脚配成复用推挽输出（50MHz）
  */
static void pwm_gpio_af(GPIO_TypeDef *port, uint8_t pin)
{
    if (pin < 8u)
    {
        uint32_t shift = (uint32_t)pin * 4u;
        uint32_t v     = port->CRL;
        v &= ~(0xFu << shift);
        v |=  (0xBu << shift);          /* MODE=11(50MHz) CNF=10(复用推挽) */
        port->CRL = v;
    }
    else
    {
        uint32_t shift = (uint32_t)(pin - 8u) * 4u;
        uint32_t v     = port->CRH;
        v &= ~(0xFu << shift);
        v |=  (0xBu << shift);
        port->CRH = v;
    }
}

/**
  * @brief 定时器时基初始化：2MHz 计数、20ms 周期
  */
static void pwm_tim_base(TIM_TypeDef *tim, uint32_t psc)
{
    tim->CR1 = 0u;
    tim->PSC = (uint16_t)(psc - 1u);
    tim->ARR = (uint16_t)(PWM_PERIOD_TICKS - 1u);
    tim->CNT = 0u;
    tim->EGR = TIM_EGR_UG;               /* 立刻装载 PSC/ARR */
}

/**
  * @brief 把某个定时器的一个比较通道设为 PWM 模式 1（带预装载）
  */
static void pwm_set_ocm_pwm(TIM_TypeDef *tim, uint8_t ccr_index)
{
    if (ccr_index < 2u)
    {
        uint32_t shift_mode = (ccr_index == 0u) ? 4u : 12u;
        uint32_t shift_pe   = (ccr_index == 0u) ? 3u : 11u;
        tim->CCMR1 |= (uint32_t)((6u << shift_mode) | (1u << shift_pe));
    }
    else
    {
        uint32_t shift_mode = (ccr_index == 2u) ? 4u : 12u;
        uint32_t shift_pe   = (ccr_index == 2u) ? 3u : 11u;
        tim->CCMR2 |= (uint32_t)((6u << shift_mode) | (1u << shift_pe));
    }
}

/**
  * @brief 使能某个比较通道的输出
  */
static void pwm_enable_channel(TIM_TypeDef *tim, uint8_t ccr_index)
{
    tim->CCER |= (uint32_t)(TIM_CCER_CC1E << (ccr_index * 4u));
}

/**
  * @brief 按脉宽更新比较寄存器
  */
static void pwm_apply_ticks(uint8_t ch, uint32_t ticks)
{
    TIM_TypeDef *tim;
    uint8_t      idx;

    if ((ch >= BSP_PWM_CH_COUNT) || (ticks > (PWM_PERIOD_TICKS - 1u)))
    {
        if (ch >= BSP_PWM_CH_COUNT)
        {
            return;
        }
        ticks = PWM_PERIOD_TICKS - 1u;
    }

    tim = s_map[ch].tim;
    idx = s_map[ch].ccr_index;

    switch (idx)
    {
        case 0u: tim->CCR1 = ticks; break;
        case 1u: tim->CCR2 = ticks; break;
        case 2u: tim->CCR3 = ticks; break;
        case 3u: tim->CCR4 = ticks; break;
        default: break;
    }
}

/* -------------------------------------------------------------------------- */
/* 公开函数                                                                   */
/* -------------------------------------------------------------------------- */

void bsp_pwm_init(void)
{
    uint32_t tim_clk_hz;
    uint32_t psc;
    uint8_t  i;

    /* ---- 1. 开启时钟 ---- */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* ---- 2. 引脚配置为复用推挽 ---- */
    for (i = 0u; i < BSP_PWM_CH_COUNT; i++)
    {
        pwm_gpio_af(s_map[i].port, s_map[i].pin);
    }

    /* ---- 3. 计算预分频：目标 2MHz 计数频率 ---- */
    tim_clk_hz = pwm_get_tim_clock_hz();
    psc        = (tim_clk_hz / PWM_TICK_HZ);

    if (psc == 0u)
    {
        psc = 1u;
    }

    /* ---- 4. 两个定时器的时基 ---- */
    pwm_tim_base(TIM2, psc);
    pwm_tim_base(TIM3, psc);

    /* ---- 5. 通道设为 PWM 模式 1 ---- */
    for (i = 0u; i < BSP_PWM_CH_COUNT; i++)
    {
        pwm_set_ocm_pwm(s_map[i].tim, s_map[i].ccr_index);
    }

    /* ---- 6. 初始 1500us 中位，避免上电甩动 ---- */
    for (i = 0u; i < BSP_PWM_CH_COUNT; i++)
    {
        s_pulse_us[i] = 1500u;
        pwm_apply_ticks(i, (uint32_t)1500u * PWM_TICKS_PER_US);
    }

    /* ---- 7. 使能各通道输出，并启动计数器 ---- */
    for (i = 0u; i < BSP_PWM_CH_COUNT; i++)
    {
        pwm_enable_channel(s_map[i].tim, s_map[i].ccr_index);
    }

    TIM2->SR  = 0u;
    TIM3->SR  = 0u;
    TIM2->CR1 = (uint32_t)(TIM_CR1_ARPE | TIM_CR1_CEN);
    TIM3->CR1 = (uint32_t)(TIM_CR1_ARPE | TIM_CR1_CEN);
}

void bsp_pwm_set_pulse_us(uint8_t ch, uint16_t pulse_us)
{
    uint16_t clamped = pulse_us;

    if (ch >= BSP_PWM_CH_COUNT)
    {
        return;
    }

    /* 钳位到舵机安全行程，绝不输出超出范围的脉宽 */
    if (clamped < BSP_PWM_PULSE_MIN_US)
    {
        clamped = BSP_PWM_PULSE_MIN_US;
    }
    else if (clamped > BSP_PWM_PULSE_MAX_US)
    {
        clamped = BSP_PWM_PULSE_MAX_US;
    }

    s_pulse_us[ch] = clamped;
    pwm_apply_ticks(ch, (uint32_t)clamped * PWM_TICKS_PER_US);
}

uint16_t bsp_pwm_get_pulse_us(uint8_t ch)
{
    if (ch >= BSP_PWM_CH_COUNT)
    {
        return 0u;
    }

    return s_pulse_us[ch];
}

void bsp_pwm_set_angle_d10(uint8_t ch, int16_t angle_d10)
{
    const bsp_pwm_cal_t *cal;
    int32_t span_angle;
    int32_t span_pulse;
    int32_t offset_angle;
    int32_t pulse;

    if (ch >= BSP_PWM_CH_COUNT)
    {
        return;
    }

    cal = &s_cal[ch];

    /* 角度先钳位到标定行程 */
    if (angle_d10 < cal->min_angle_d10)
    {
        angle_d10 = cal->min_angle_d10;
    }
    else if (angle_d10 > cal->max_angle_d10)
    {
        angle_d10 = cal->max_angle_d10;
    }

    span_angle   = (int32_t)cal->max_angle_d10 - (int32_t)cal->min_angle_d10;
    span_pulse   = (int32_t)cal->max_pulse_us   - (int32_t)cal->min_pulse_us;
    offset_angle = (int32_t)angle_d10 - (int32_t)cal->min_angle_d10;

    if (span_angle == 0)
    {
        return;
    }

    /* 线性映射：pulse = min_pulse + (angle - min_angle) * span_pulse / span_angle */
    pulse = (int32_t)cal->min_pulse_us + (offset_angle * span_pulse) / span_angle;

    bsp_pwm_set_pulse_us(ch, (uint16_t)pulse);
}

void bsp_pwm_set_cal(uint8_t ch, const bsp_pwm_cal_t *cal)
{
    if ((ch >= BSP_PWM_CH_COUNT) || (cal == 0))
    {
        return;
    }

    s_cal[ch] = *cal;
}

const bsp_pwm_cal_t *bsp_pwm_get_cal(uint8_t ch)
{
    if (ch >= BSP_PWM_CH_COUNT)
    {
        return 0;
    }

    return &s_cal[ch];
}
