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
    /* 角度约定与协议一致：0=500us，90=1500us，180=2500us（单位 0.1 度） */
    { 450,     50,   900, -1, 0 },  /* CH0 夹爪：0°=闭合(1500us)、90°=张开(500us)，zero 为映射中心 */
    { 900,     50,  1750, 1, 0 },   /* CH1 小臂：实测 550~2450us -> 4.5°~175.5° */
    { 900,    400,  1400, 1, 0 },   /* CH2 大臂：实测 950~2050us -> 40.5°~139.5° */
    { 900,     50,  1750, 1, 0 }    /* CH3 底座：实测 550~2450us -> 4.5°~175.5° */
};

/**
  * @brief 上电回零角度（逻辑角，0.1 度）
  *
  * 与映射中心 zero_d10 区分：
  *   zero_d10 决定「逻辑角 -> 物理角」的镜像中心
  *   home_d10 决定上电时走到哪个姿态
  *
  * 夹爪 dir = -1，逻辑 0 度对应物理 90 度（1500us，闭合）
  */
static const int16_t s_home_d10[APP_ARM_JOINT_COUNT] =
{
    0,      /* CH0 夹爪：闭合 */
    900,    /* CH1 小臂：竖直 */
    900,    /* CH2 大臂：竖直 */
    900     /* CH3 底座：朝前 */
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
        s_target_d10[j] = s_home_d10[j];
        s_angle_d10[j]  = s_home_d10[j];
        arm_output(j, s_home_d10[j]);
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


/* -------------------------------------------------------------------------- */
/* 演示用延时                                                                 */
/* -------------------------------------------------------------------------- */

/**
  * @brief 自检时每个测试点的停留时间（毫秒）
  *
  * 0 = 快速自检（不可见，仅验证逻辑）
  * >0 = 演示模式，每个钳位测试点停留指定时间，肉眼可见
  *
  * 72MHz 下约 7300 次空转 ≈ 1ms
  */
#define APP_T3_SELFTEST_DWELL_MS   400u

/**
  * @brief 粗略毫秒延时（纯空转，不依赖 SysTick）
  */
static void arm_wait_ms(uint32_t ms)
{
    volatile uint32_t n = ms * 7300u;

    while (n > 0u)
    {
        __asm volatile ("nop");
        n--;
    }
}

uint8_t app_arm_selftest(void)
{
    uint8_t  fail = 0u;
    uint8_t  j;
    const int16_t over = 200;   /* 故意超出软限位 20.0 度 */

    for (j = 0u; j < APP_ARM_JOINT_COUNT; j++)
    {
        const app_arm_limit_t *lim = &s_limit[j];
        uint8_t  c_hi;
        uint8_t  c_lo;
        int16_t  a_hi;
        int16_t  a_lo;
        uint16_t p_hi;
        uint16_t p_lo;

        /* ---- 测上限：下发 max + 20 度 ---- */
        c_hi = app_arm_set_angle(j, (int16_t)(lim->max_d10 + over));
        a_hi = app_arm_get_angle(j);
        p_hi = bsp_pwm_get_pulse_us(j);
        arm_wait_ms(APP_T3_SELFTEST_DWELL_MS);

        /* ---- 测下限：下发 min - 20 度 ---- */
        c_lo = app_arm_set_angle(j, (int16_t)(lim->min_d10 - over));
        a_lo = app_arm_get_angle(j);
        p_lo = bsp_pwm_get_pulse_us(j);
        arm_wait_ms(APP_T3_SELFTEST_DWELL_MS);

        /* ---- 本关节测完，先回中位，再看下一个关节 ---- */
        (void)app_arm_set_angle(j, lim->zero_d10);
        arm_wait_ms(APP_T3_SELFTEST_DWELL_MS);


        /* 判据：钳位标志置位 + 角度被限制在边界 */
        if ((c_hi == 0u) || (c_lo == 0u))         { fail |= (uint8_t)(1u << j); }
        if (a_hi != lim->max_d10)                 { fail |= (uint8_t)(1u << j); }
        if (a_lo != lim->min_d10)                 { fail |= (uint8_t)(1u << j); }
        if ((p_hi < 500u) || (p_hi > 2500u))      { fail |= (uint8_t)(1u << j); }
        if ((p_lo < 500u) || (p_lo > 2500u))      { fail |= (uint8_t)(1u << j); }


    }

    /* 恢复零位 */
    for (j = 0u; j < APP_ARM_JOINT_COUNT; j++)
    {
        (void)app_arm_set_angle(j, s_home_d10[j]);
    }

    arm_wait_ms(APP_T3_SELFTEST_DWELL_MS);

    /* 清掉自检造成的钳位标志（自检不算运行期故障） */
    s_clamp_flags = 0u;

    return fail;
}
