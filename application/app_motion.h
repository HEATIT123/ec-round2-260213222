/**
  ******************************************************************************
  * @file    app_motion.h
  * @brief   多轴联动插补（T2）：梯形 / S 曲线速度规划，200Hz 插补
  *
  * 关键点：
  *   1. 所有轴共用一个时间进度 s(t) ∈ [0,1]，
  *      各自位移 = Δq_i × s(t)  ->  保证同起同停
  *   2. 插补周期 5ms（200Hz），满足"插补不低于 200Hz"
  *   3. 速度连续（梯形）/ 加速度也连续（S 曲线），满足"角速度无跳变"
  ******************************************************************************
  */
#ifndef APP_MOTION_H
#define APP_MOTION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 插补周期（毫秒）：5ms = 200Hz */
#define APP_MOTION_PERIOD_MS    5u

/** 关节数量 */
#define APP_MOTION_AXES         4u

/**
  * @brief 启动一次多轴联动
  * @param target      目标角（逻辑角，0.1 度），顺序与 app_arm 关节一致
  * @param duration_ms 预计运动时间，0 表示阶跃（立即到位）
  * @param profile     0 阶跃 / 1 梯形 / 2 S 曲线
  * @return 1 已启动；0 参数非法
  */
uint8_t app_motion_start(const int16_t target[APP_MOTION_AXES],
                         uint16_t duration_ms,
                         uint8_t profile);

/**
  * @brief 周期调用（内部按 5ms 节流），推进插补并输出到舵机
  */
void app_motion_poll(void);

/**
  * @brief 是否正在运动
  */
uint8_t app_motion_is_moving(void);

/**
  * @brief 立即停止（保持当前位置，不输出新目标）
  */
void app_motion_stop(void);

/**
  * @brief 当前插补进度（0~1000，调试/上报用）
  */
uint16_t app_motion_get_progress(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MOTION_H */
