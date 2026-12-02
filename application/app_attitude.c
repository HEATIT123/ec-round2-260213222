/**
  ******************************************************************************
  * @file    app_attitude.c
  * @brief   姿态解算实现（T4）
  ******************************************************************************
  */
#include "app_attitude.h"
#include "bsp_i2c.h"
#include "bsp_mpu6050.h"
#include "stm32f1xx_hal.h"

#include <math.h>

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                   */
/* -------------------------------------------------------------------------- */

/** 一阶低通滤波系数（0~100，越大越平滑、越滞后） */
#define PITCH_FILTER_WEIGHT   80

/** 最近一次原始数据（换算后） */
static int16_t s_ax_mg;
static int16_t s_ay_mg;
static int16_t s_az_mg;
static int16_t s_gx_dps10;
static int16_t s_gy_dps10;
static int16_t s_gz_dps10;
static int16_t s_temp_d10;

/** 滤波后的俯仰角（0.1 度） */
static int16_t s_pitch_d10;

/** 初始化是否成功 */
static uint8_t s_inited;

/** 连续失败计数 */
static uint16_t s_fail_count;

/** 上次采样时刻 */
static uint32_t s_last_tick;
static uint32_t s_retry_tick = 0u;

/* ---- 调试用（可从 RAM 直接读取） ---- */
volatile uint8_t  g_att_dbg_probe;   /* probe 0x68 的返回：0=有应答 */
volatile uint8_t  g_att_dbg_raw;     /* WHO_AM_I 读到的原始字节 */
volatile uint8_t  g_att_dbg_rc;      /* bsp_i2c1_read 的返回码 */
volatile uint8_t  g_att_dbg_init;    /* bsp_mpu6050_init 的返回码 */

/* -------------------------------------------------------------------------- */
/* 私有函数                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 由加速度分量计算倾角（单位 0.1 度）
  *
  * pitch = atan2(ax, sqrt(ay^2 + az^2))          （绕 Y 轴俯仰）
  * roll  = atan2(ay, sqrt(ax^2 + az^2))
  *
  * 这里只输出 pitch，对应机械臂末端的俯仰。
  */
/**
  * @brief 安装方式
  *
  * 0 = 模块正面朝外（PCB 法线水平、垂直于转轴）：用 X 轴对竖直面的倾角
  * 1 = 模块贴在连杆侧面（PCB 法线 ≈ 关节转轴）：用 PCB 平面内的重力分量
  *
  * 实测本机为方式 1：静止时重力主要落在 Y 轴，且反推的转轴 ≈ Z 轴。
  */
/* 参考重力向量（回零姿态时记录），安装方向无关 */
static float s_ref[3] = { 0.0f, 0.0f, 0.0f };
static uint8_t s_ref_ok = 0u;

/* 倾角微调（0.1 度）：补偿标定时手臂未完全竖直的系统偏差 */
#define ATT_PITCH_TRIM_D10   (-30)
static uint32_t s_boot_tick = 0u;

static int16_t calc_pitch_d10(int16_t ax, int16_t ay, int16_t az)
{
    float gx = (float)ax, gy = (float)ay, gz = (float)az;
    float n = sqrtf(gx*gx + gy*gy + gz*gz);
    float dot, ang;

    if (n < 500.0f) { return 0; }
    gx /= n; gy /= n; gz /= n;

    if (s_ref_ok == 0u)
    {
        s_ref[0] = gx; s_ref[1] = gy; s_ref[2] = gz;
        s_ref_ok = 1u;
        return 0;
    }

    dot = gx*s_ref[0] + gy*s_ref[1] + gz*s_ref[2];
    if (dot > 1.0f)  { dot = 1.0f; }
    if (dot < -1.0f) { dot = -1.0f; }

    ang = acosf(dot) * 57.29578f;

    /* 符号：用当前向量相对参考在 X 方向的变化判断 */
    if ((gx - s_ref[0]) > 0.0f) { ang = -ang; }

    return (int16_t)((ang * 10.0f) + (float)ATT_PITCH_TRIM_D10);
}


/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

uint8_t app_attitude_init(void)
{
    uint8_t rc;

    s_inited     = 0u;
    s_fail_count = 0u;
    s_pitch_d10  = 0;
    s_last_tick  = HAL_GetTick();
    s_boot_tick  = s_last_tick;
    s_ref_ok     = 0u;

    /* I2C1 底层初始化（400kHz） */
    bsp_i2c1_init();

    /* 给器件上电稳定时间 */
    {
        volatile uint32_t n = 200000u;
        while (n > 0u)
        {
            n--;
        }
    }

    g_att_dbg_probe = bsp_i2c1_probe(0x68u);

    {
        uint8_t who = 0u;
        g_att_dbg_rc = bsp_i2c1_read(0x68u, 0x75u, &who, 1u);
        g_att_dbg_raw = who;
    }

    rc = bsp_mpu6050_init();
    g_att_dbg_init = rc;

    if (rc != 0u)
    {
        return rc;
    }

    s_inited = 1u;

    return 0u;
}

void app_attitude_poll(void)
{
    uint32_t   now;
    mpu6050_raw_t raw;
    int16_t    ax, ay, az;
    int16_t    pitch_now;

    now = HAL_GetTick();

    if ((uint32_t)(now - s_last_tick) < APP_ATTITUDE_PERIOD_MS)
    {
        return;
    }

    s_last_tick = now;

    if (s_inited == 0u)
    {
        /* 初始化失败（例如上电时传感器未接）——每秒重试一次，
         * 支持运行中重新接入后自动恢复 */
        if ((uint32_t)(now - s_retry_tick) >= 1000u)
        {
            s_retry_tick = now;

            if (bsp_mpu6050_init() == 0u)
            {
                s_inited     = 1u;
                s_fail_count = 0u;
            }
        }
        return;
    }

    if (bsp_mpu6050_read_raw(&raw) != 0u)
    {
        if (s_fail_count < 0xFFFFu)
        {
            s_fail_count++;
        }
        return;
    }

    bsp_mpu6050_accel_mg(&raw, &ax, &ay, &az);

    /* ---- 数据合理性校验 ----
     *
     * 断线时（例如拔掉 SDA），总线可能被悬空电平误判为 ACK，
     * 读回全 0 或全 1 的垃圾数据，仅靠 I2C 返回码无法识别。
     *
     * 静止或运动时，合加速度都应接近 1g（约 1000mg）。
     * 偏离过大即判定为传感器失效。
     */
    {
        int32_t mag_sq = (int32_t)ax * ax + (int32_t)ay * ay + (int32_t)az * az;

        /* 0.3g^2 = 90000，2.0g^2 = 4000000 */
        if ((mag_sq < 90000) || (mag_sq > 4000000))
        {
            if (s_fail_count < 0xFFFFu)
            {
                s_fail_count++;
            }
            return;
        }
    }

    s_fail_count = 0u;

    s_ax_mg = ax;
    s_ay_mg = ay;
    s_az_mg = az;

    s_gx_dps10 = (int16_t)(((int32_t)raw.gx * 10) / 131);
    s_gy_dps10 = (int16_t)(((int32_t)raw.gy * 10) / 131);
    s_gz_dps10 = (int16_t)(((int32_t)raw.gz * 10) / 131);

    s_temp_d10 = bsp_mpu6050_temp_d10(&raw);

    pitch_now = calc_pitch_d10(ax, ay, az);

    /* 一阶低通：y = (w*y_prev + (100-w)*x) / 100 */
    s_pitch_d10 = (int16_t)(((int32_t)PITCH_FILTER_WEIGHT * s_pitch_d10 +
                             (int32_t)(100 - PITCH_FILTER_WEIGHT) * pitch_now) / 100);
}

void app_attitude_zero_calibrate(void)
{
    mpu6050_raw_t raw;
    int16_t ax, ay, az;
    float gx, gy, gz, n;

    if (bsp_mpu6050_read_raw(&raw) != 0u)
    {
        return;
    }

    bsp_mpu6050_accel_mg(&raw, &ax, &ay, &az);

    gx = (float)ax; gy = (float)ay; gz = (float)az;
    n  = sqrtf(gx*gx + gy*gy + gz*gz);

    if (n < 500.0f)
    {
        return;
    }


    s_ref[0] = gx / n;
    s_ref[1] = gy / n;
    s_ref[2] = gz / n;
    s_ref_ok = 1u;

    s_pitch_d10 = 0;
}

int16_t app_attitude_get_pitch_d10(void)
{
    return s_pitch_d10;
}

uint8_t app_attitude_is_valid(void)
{
    if ((s_inited == 0u) || (s_fail_count >= APP_ATTITUDE_FAIL_LIMIT))
    {
        return 0u;
    }

    return 1u;
}

uint16_t app_attitude_get_fail_count(void)
{
    return s_fail_count;
}

void app_attitude_get_raw(int16_t *ax_mg, int16_t *ay_mg, int16_t *az_mg,
                          int16_t *gx_dps10, int16_t *gy_dps10, int16_t *gz_dps10,
                          int16_t *temp_d10)
{
    if (ax_mg != 0)    { *ax_mg = s_ax_mg; }
    if (ay_mg != 0)    { *ay_mg = s_ay_mg; }
    if (az_mg != 0)    { *az_mg = s_az_mg; }
    if (gx_dps10 != 0) { *gx_dps10 = s_gx_dps10; }
    if (gy_dps10 != 0) { *gy_dps10 = s_gy_dps10; }
    if (gz_dps10 != 0) { *gz_dps10 = s_gz_dps10; }
    if (temp_d10 != 0) { *temp_d10 = s_temp_d10; }
}

