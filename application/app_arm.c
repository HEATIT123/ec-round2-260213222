/**
  ******************************************************************************
  * @file    app_arm.c
  * @brief   机械臂应用层实现：零位、方向、软限位、状态位（T3）
  ******************************************************************************
  */
#include "app_arm.h"
#include "bsp_pwm.h"

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * 各关节标定参数
  *
  * 默认值：零位 0 度、行程 -90~+90 度、方向正向。
  * 实测标定后按关节逐个调用 app_arm_set_limit() 覆盖。
  *
  * 注意：这里的角度是【逻辑角】，与舵机实际转向的对应关系由 dir 决定。
  */
static app_arm_limit_t s_limit[APP_ARM_JOINT_COUNT] =
{
    { 0, -900,  900, 1, 0 },   /* CH0 夹爪：无重力负载，不需补偿 */
    { 0, -300,  600, 1, 0 },   /* CH1 小臂：承重关节，行程先保守 */
    { 0, -300,  600, 1, 0 },   /* CH2 大臂：承重关节 */
    { 0, -900,  900, 1, 0 }    /* CH3 底座：水平旋转，无重力影响 */
};

/** 各关节当前逻辑角度（0.1 度） */
static int16_t s_angle_d10[APP_ARM_JOINT_COUNT];

/** 各关节当前目标逻辑角度 */
static int16_t s_target_d10[APP_ARM_JOINT_COUNT];

/** 状态位 */
static uint8_t s_status = 0u;

/** 钳位标志位图 */
static uint8_t s_clamp_flags = 0u;

/** 回零完成标志 */
static uint8_t s_homed = 0u;

/* -------------------------------------------------------------------------- */
/* 私有函数                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 逻辑角 -> 物理角（应用方向参数）
  *
  * phys = zero + dir * (logic - zero)
  */
static int16_t arm_logic_to_phys(uint8_t joint, int16_t logic_d10)
{
    const app_arm_limit_t *lim = &s_limit[joint];
    int32_t phys;

    phys = (int32_t)lim->zero_d10 + (int32_t)lim->dir * ((int32_t)logic_d10 - (int32_t)lim->zero_d10);

    /* 叠加重力下垂补偿 */
    phys += (int32_t)lim->bias_d10;

    if (phys > 32767)
    {
        phys = 32767;
    }
    else if (phys < -32768)
    {
        phys = -32768;
    }

    return (int16_t)phys;
}

/**
  * @brief 把逻辑角限制到软限位内
  * @return 1 表示发生了钳位
  */
static uint8_t arm_clamp(uint8_t joint, int16_t *angle_d10)
{
    const app_arm_limit_t *lim = &s_limit[joint];

    if (*angle_d10 < lim->min_d10)
    {
        *angle_d10 = lim->min_d10;
        return 1u;
    }

    if (*angle_d10 > lim->max_d10)
    {
        *angle_d10 = lim->max_d10;
        return 1u;
    }

    return 0u;
}

/**
  * @brief 把一个逻辑角真正输出到舵机
  */
static void arm_output(uint8_t joint, int16_t logic_d10)
{
    bsp_pwm_set_angle_d10(joint, arm_logic_to_phys(joint, logic_d10));
}

/* -------------------------------------------------------------------------- */
/* 公开函数                                                                   */
/* -------------------------------------------------------------------------- */

void app_arm_init(void)
{
    uint8_t j;

    s_status      = 0u;
    s_clamp_flags = 0u;
    s_homed       = 0u;

    /* ---- 上电自动回零 ---- */
    s_status |= APP_ARM_ST_HOMING;

    for (j = 0u; j < APP_ARM_JOINT_COUNT; j++)
    {
        s_target_d10[j] = s_limit[j].zero_d10;
        s_angle_d10[j]  = s_limit[j].zero_d10;
        arm_output(j, s_limit[j].zero_d10);
    }

    s_status &= (uint8_t)(~APP_ARM_ST_HOMING);
    s_homed   = 1u;
}

void app_arm_set_limit(uint8_t joint, const app_arm_limit_t *lim)
{
    if ((joint >= APP_ARM_JOINT_COUNT) || (lim == 0))
    {
        return;
    }

    /* 参数自检：下限必须小于上限 */
    if (lim->min_d10 >= lim->max_d10)
    {
        return;
    }

    s_limit[joint] = *lim;
}

const app_arm_limit_t *app_arm_get_limit(uint8_t joint)
{
    if (joint >= APP_ARM_JOINT_COUNT)
    {
        return 0;
    }

    return &s_limit[joint];
}

uint8_t app_arm_set_angle(uint8_t joint, int16_t angle_d10)
{
    int16_t clamped;
    uint8_t was_clamped;

    if (joint >= APP_ARM_JOINT_COUNT)
    {
        return 0u;
    }

    clamped     = angle_d10;
    was_clamped = arm_clamp(joint, &clamped);

    if (was_clamped != 0u)
    {
        s_clamp_flags |= (uint8_t)(1u << joint);
    }

    s_target_d10[joint] = clamped;
    s_angle_d10[joint]  = clamped;
    arm_output(joint, clamped);

    return was_clamped;
}

int16_t app_arm_get_angle(uint8_t joint)
{
    if (joint >= APP_ARM_JOINT_COUNT)
    {
        return 0;
    }

    return s_angle_d10[joint];
}

int16_t app_arm_get_target(uint8_t joint)
{
    if (joint >= APP_ARM_JOINT_COUNT)
    {
        return 0;
    }

    return s_target_d10[joint];
}

uint8_t app_arm_get_status(void)
{
    return s_status;
}

uint8_t app_arm_get_clamp_flags(void)
{
    return s_clamp_flags;
}

void app_arm_clear_flags(void)
{
    s_clamp_flags = 0u;
    s_status &= (uint8_t)(~(APP_ARM_ST_FAULT | APP_ARM_ST_CMD_TIMEOUT));
}

uint8_t app_arm_is_homed(void)
{
    return s_homed;
}
