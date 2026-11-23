/**
  ******************************************************************************
  * @file    bsp_pwm.h
  * @brief   5 通道 50Hz 舵机 PWM 驱动（TIM2 CH1 + TIM3 CH1~CH4）
  *
  * 对应考核 T1：>=4 路独立 50Hz PWM，脉宽 500~2500us，步进 <= 2us
  *
  * 定时器配置：计数频率 2MHz（0.5us/tick），周期 20ms（ARR = 39999）
  * 因此脉宽分辨率 0.5us，优于考核要求的 1us。
  ******************************************************************************
  */
#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 通道数量（机械臂 5 个舵机：底座/肩/肘/夹爪 + 腕部转向） */
#define BSP_PWM_CH_COUNT      5u

/** PWM 频率（舵机标准 50Hz） */
#define BSP_PWM_FREQ_HZ       50u

/** 脉宽范围（us）—— SG90 标称 500~2500us */
#define BSP_PWM_PULSE_MIN_US  500u
#define BSP_PWM_PULSE_MAX_US  2500u

/** 角度上下限（单位 0.1 度，用于整数运算） */
#define BSP_PWM_ANGLE_MIN_D10 (-900)
#define BSP_PWM_ANGLE_MAX_D10 (900)

/**
  * @brief 单通道标定参数
  *
  * 每个关节的行程、零位与方向都不同，因此逐通道保存。
  * 角度 -> 脉宽的线性映射参数集中在这里，不散落在代码中。
  */
typedef struct
{
    uint16_t min_pulse_us;   /**< 对应 min_angle 的脉宽（us） */
    uint16_t max_pulse_us;   /**< 对应 max_angle 的脉宽（us） */
    int16_t  min_angle_d10;  /**< 最小角度（0.1 度） */
    int16_t  max_angle_d10;  /**< 最大角度（0.1 度） */
} bsp_pwm_cal_t;

/**
  * @brief 初始化 4 路 PWM 输出
  *
  * 上电后所有通道输出 1500us 中位脉宽，避免舵机上电瞬间甩动。
  */
void bsp_pwm_init(void);

/**
  * @brief 设置某通道的脉宽
  * @param ch       通道号 0~3
  * @param pulse_us 脉宽（us），内部会钳位到 500~2500us
  */
void bsp_pwm_set_pulse_us(uint8_t ch, uint16_t pulse_us);

/**
  * @brief 读取某通道当前脉宽（us）
  */
uint16_t bsp_pwm_get_pulse_us(uint8_t ch);

/**
  * @brief 设置某通道的目标角度
  * @param ch        通道号 0~3
  * @param angle_d10 角度，单位 0.1 度（例如 900 表示 90.0 度）
  */
void bsp_pwm_set_angle_d10(uint8_t ch, int16_t angle_d10);

/**
  * @brief 更新某通道的标定参数
  * @param ch  通道号 0~3
  * @param cal 标定参数指针（拷贝保存）
  */
void bsp_pwm_set_cal(uint8_t ch, const bsp_pwm_cal_t *cal);

/**
  * @brief 读取某通道的标定参数
  */
const bsp_pwm_cal_t *bsp_pwm_get_cal(uint8_t ch);

#ifdef __cplusplus
}
#endif

#endif /* BSP_PWM_H */
