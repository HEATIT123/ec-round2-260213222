/**
  ******************************************************************************
  * @file    app_motion.c
  * @brief   多轴联动插补实现（T2）
  *
  * 速度规划说明
  * -------------
  * 设总行程时间为 T，归一化时间 u = t / T（0~1），进度 s(u) ∈ [0,1]。
  *
  * 梯形（profile = 1）：
  *   加速段 0~u1、匀速段 u1~u2、减速段 u2~1，取 u1 = u2 = 0.25 / 0.75
  *   保证速度连续、加速度为常数跳变
  *
  * S 曲线（profile = 2）：
  *   s(u) = 10u^3 - 15u^4 + 6u^5
  *   起止处速度与加速度均为 0，加加速度有限 -> 无冲击
  *
  * 所有轴共用同一个 s(u)，因此天然同起同停。
  ******************************************************************************
  */
#include "app_motion.h"
#include "app_arm.h"
#include "stm32f1xx_hal.h"

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                   */
/* -------------------------------------------------------------------------- */

/** 起点角度 */
static int16_t s_start[APP_MOTION_AXES];

/** 终点角度 */
static int16_t s_end[APP_MOTION_AXES];

/** 每个轴的行程 Δq */
static int32_t s_delta[APP_MOTION_AXES];

/** 运动总时长（毫秒） */
static uint16_t s_duration_ms;

/** 当前规划方式 */
static uint8_t s_profile;

/** 已运动时间 */
static uint16_t s_elapsed_ms;

/** 上次插补时刻 */
static uint32_t s_last_tick;

/** 是否在运动中 */
static uint8_t s_moving;

/** 进度（0~1000） */
static uint16_t s_progress;

/* -------------------------------------------------------------------------- */
/* 速度规划                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 计算归一化进度 s(u)，u 为 0~1000 的千分比
  * @return 0~1000 的千分比进度
  */
static uint16_t profile_s(uint16_t u)
{
    float un;
    float s;

    if (u >= 1000u)
    {
        return 1000u;
    }

    if (u == 0u)
    {
        return 0u;
    }

    un = (float)u / 1000.0f;

    if (s_profile == 1u)
    {
        /* 梯形：加速 25%、匀速 50%、减速 25%，保证速度连续 */
        const float u1 = 0.25f;
        const float a  = 5.33333f;

        if (un <= u1)
        {
            s = 0.5f * a * un * un;
        }
        else if (un <= (1.0f - u1))
        {
            s = 0.5f * a * u1 * u1 + (un - u1) * (1.0f / (1.0f - u1));
        }
        else
        {
            float r = 1.0f - un;
            s = 1.0f - 0.5f * a * r * r;
        }
    }
    else
    {
        /* S 曲线：s = 10u^3 - 15u^4 + 6u^5，起止速度与加速度均为 0 */
        s = un * un * un * (10.0f - 15.0f * un + 6.0f * un * un);
    }

    if (s < 0.0f)
    {
        s = 0.0f;
    }
    else if (s > 1.0f)
    {
        s = 1.0f;
    }

    return (uint16_t)(s * 1000.0f + 0.5f);
}

/* 私有函数                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 按进度 s（0~1000）输出各轴位置
  */
static void apply_progress(uint16_t s)
{
    uint8_t j;
    int32_t pos;

    for (j = 0u; j < APP_MOTION_AXES; j++)
    {
        pos = (int32_t)s_start[j] + (s_delta[j] * (int32_t)s) / 1000;

        if (pos > 32767)
        {
            pos = 32767;
        }
        else if (pos < -32768)
        {
            pos = -32768;
        }

        /* app_arm 内部仍会做软限位钳位 */
        (void)app_arm_set_angle(j, (int16_t)pos);
    }
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

uint8_t app_motion_start(const int16_t target[APP_MOTION_AXES],
                         uint16_t duration_ms,
                         uint8_t profile)
{
    uint8_t j;

    if (target == 0)
    {
        return 0u;
    }

    if ((profile > 2u) || (duration_ms == 0u) || (profile == 0u))
    {
        /* 阶跃或非法时长：立即到位 */
        for (j = 0u; j < APP_MOTION_AXES; j++)
        {
            (void)app_arm_set_angle(j, target[j]);
        }
        s_moving   = 0u;
        s_progress = 1000u;
        return 1u;
    }

    for (j = 0u; j < APP_MOTION_AXES; j++)
    {
        s_start[j] = app_arm_get_angle(j);
        s_end[j]   = target[j];
        s_delta[j] = (int32_t)target[j] - (int32_t)s_start[j];
    }

    s_duration_ms = duration_ms;
    s_profile     = profile;
    s_elapsed_ms  = 0u;
    s_last_tick   = HAL_GetTick();
    s_moving      = 1u;
    s_progress    = 0u;

    return 1u;
}

void app_motion_poll(void)
{
    uint32_t now;
    uint16_t u;
    uint16_t s;

    if (s_moving == 0u)
    {
        return;
    }

    now = HAL_GetTick();

    if ((uint32_t)(now - s_last_tick) < APP_MOTION_PERIOD_MS)
    {
        return;
    }

    s_last_tick = now;
    s_elapsed_ms = (uint16_t)(s_elapsed_ms + APP_MOTION_PERIOD_MS);

    if (s_elapsed_ms >= s_duration_ms)
    {
        /* 到位：输出精确终点 */
        apply_progress(1000u);
        s_progress = 1000u;
        s_moving   = 0u;
        return;
    }

    u = (uint16_t)(((uint32_t)s_elapsed_ms * 1000u) / s_duration_ms);
    s = profile_s(u);

    s_progress = s;
    apply_progress(s);
}

uint8_t app_motion_is_moving(void)
{
    return s_moving;
}

void app_motion_stop(void)
{
    s_moving   = 0u;
    s_progress = 1000u;
}

uint16_t app_motion_get_progress(void)
{
    return s_progress;
}
