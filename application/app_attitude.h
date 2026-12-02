/**
  ******************************************************************************
  * @file    app_attitude.h
  * @brief   姿态解算应用层（T4）：倾角计算、滤波、故障检测
  *
  * 职责：
  *   1. 周期读取 MPU6050 原始数据
  *   2. 由加速度分量计算末端俯仰角 pitch（一阶低通滤波）
  *   3. I²C 读失败时置故障：1 秒内停止运动并上报
  ******************************************************************************
  */
#ifndef APP_ATTITUDE_H
#define APP_ATTITUDE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 采样周期（毫秒） */
#define APP_ATTITUDE_PERIOD_MS    20u

/** 连续读取失败多少次判定为传感器失效（20ms × 50 = 1 秒） */
#define APP_ATTITUDE_FAIL_LIMIT   50u

/**
  * @brief 初始化（I2C + MPU6050）
  * @return 0 成功；非 0 失败（I2C 或器件无应答）
  */
uint8_t app_attitude_init(void);

/**
  * @brief 周期调用（内部按周期节流）
  */
void app_attitude_poll(void);

/**
  * @brief 当前俯仰角（0.1 度）
  */
int16_t app_attitude_get_pitch_d10(void);

/**
  * @brief 传感器是否正常
  * @return 1 正常；0 失效
  */
uint8_t app_attitude_is_valid(void);

/**
  * @brief 最近一次故障计数（调试用）
  */
uint16_t app_attitude_get_fail_count(void);

/**
  * @brief 把当前重力向量记为参考（零点标定）
  *
  * 调用后立即把 pitch 归零，后续读数都相对这个姿态。
  * 用于"手臂竖直时标定零点"。
  */
void app_attitude_zero_calibrate(void);

/**
  * @brief 最近一次原始数据（调试上报用）
  */
void app_attitude_get_raw(int16_t *ax_mg, int16_t *ay_mg, int16_t *az_mg,
                          int16_t *gx_dps10, int16_t *gy_dps10, int16_t *gz_dps10,
                          int16_t *temp_d10);

#ifdef __cplusplus
}
#endif

#endif /* APP_ATTITUDE_H */
