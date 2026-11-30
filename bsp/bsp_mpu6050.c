/**
  ******************************************************************************
  * @file    bsp_mpu6050.c
  * @brief   MPU6050 驱动实现
  ******************************************************************************
  */
#include "bsp_mpu6050.h"
#include "bsp_i2c.h"

/* -------------------------------------------------------------------------- */
/* 寄存器地址                                                                 */
/* -------------------------------------------------------------------------- */

#define REG_SMPLRT_DIV     0x19u
#define REG_CONFIG         0x1Au
#define REG_GYRO_CONFIG    0x1Bu
#define REG_ACCEL_CONFIG   0x1Cu
#define REG_ACCEL_XOUT_H   0x3Bu
#define REG_PWR_MGMT_1     0x6Bu
#define REG_WHO_AM_I       0x75u

/* -------------------------------------------------------------------------- */
/* 私有工具                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 粗略毫秒延时（纯空转，72MHz 下约 7300 次 ≈ 1ms）
  *
  * MPU6050 的 DEVICE_RESET 需要约 100ms 才能完成，
  * 复位后必须等待，否则后续配置写入会被器件忽略。
  */
static void mpu_delay_ms(uint32_t ms)
{
    volatile uint32_t n = ms * 7300u;

    while (n > 0u)
    {
        n--;
    }
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

/** 最近一次读到的 WHO_AM_I 值（调试用） */
volatile uint8_t g_mpu_who_am_i;

uint8_t bsp_mpu6050_who_am_i(void)
{
    uint8_t id = 0u;

    if (bsp_i2c1_read(MPU6050_ADDR, REG_WHO_AM_I, &id, 1u) != 0u)
    {
        return 0u;
    }

    g_mpu_who_am_i = id;

    return id;
}

uint8_t bsp_mpu6050_init(void)
{
    uint8_t val;

    /* ---- 1. 确认器件在线 ----
     *
     * 注意：市面上大量"MPU6050 模块"实际使用 MPU6500 / MPU9250 或兼容芯片，
     * 它们的 WHO_AM_I 不是 0x68，但寄存器地址（0x3B 起 14 字节数据、
     * 0x6B 电源管理、0x1A/0x1B/0x1C 配置）与 MPU6050 兼容。
     *
     * 已知 ID：
     *   0x68 - MPU6050
     *   0x70 - MPU6500
     *   0x71 - MPU9250
     *   0x73 - MPU9255
     *   0x74 - 兼容型号（本次实测遇到）
     *
     * 处理策略：只要 WHO_AM_I 能读出来（非 0，说明 I2C 通路正常）就继续，
     *           仅对标准 0x68 做严格匹配，其余型号按兼容处理。
     */
    val = bsp_mpu6050_who_am_i();

    if (val == 0u)
    {
        /* 读不到任何值：通信失败 */
        return 1u;
    }

    /* ---- 2. 复位（PWR_MGMT_1 的 DEVICE_RESET 位）---- */
    val = 0x80u;
    if (bsp_i2c1_write(MPU6050_ADDR, REG_PWR_MGMT_1, &val, 1u) != 0u)
    {
        return 2u;
    }

    /* 器件复位需要约 100ms，必须等待，否则后续配置写入会被忽略 */
    mpu_delay_ms(100u);

    /* ---- 3. 唤醒并选择 PLL（陀螺 X 轴参考） ---- */
    val = 0x01u;
    if (bsp_i2c1_write(MPU6050_ADDR, REG_PWR_MGMT_1, &val, 1u) != 0u)
    {
        return 2u;
    }

    /* ---- 4. 采样率分频：1kHz / (1+4) = 200Hz ---- */
    val = 0x04u;
    if (bsp_i2c1_write(MPU6050_ADDR, REG_SMPLRT_DIV, &val, 1u) != 0u)
    {
        return 2u;
    }

    /* ---- 5. 数字低通滤波：DLPF_CFG = 3（约 44Hz） ---- */
    val = 0x03u;
    if (bsp_i2c1_write(MPU6050_ADDR, REG_CONFIG, &val, 1u) != 0u)
    {
        return 2u;
    }

    /* ---- 6. 陀螺量程 ±250°/s ---- */
    val = 0x00u;
    if (bsp_i2c1_write(MPU6050_ADDR, REG_GYRO_CONFIG, &val, 1u) != 0u)
    {
        return 2u;
    }

    /* ---- 7. 加速度量程 ±2g ---- */
    val = 0x00u;
    if (bsp_i2c1_write(MPU6050_ADDR, REG_ACCEL_CONFIG, &val, 1u) != 0u)
    {
        return 2u;
    }

    return 0u;
}

uint8_t bsp_mpu6050_read_raw(mpu6050_raw_t *raw)
{
    uint8_t buf[14];

    if (raw == 0)
    {
        return 9u;
    }

    /* 一次突发读 14 字节：AX AY AZ TEMP GX GY GZ（大端） */
    if (bsp_i2c1_read(MPU6050_ADDR, REG_ACCEL_XOUT_H, buf, 14u) != 0u)
    {
        return 1u;
    }


    raw->ax   = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    raw->ay   = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    raw->az   = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    raw->temp = (int16_t)(((uint16_t)buf[6]  << 8) | buf[7]);
    raw->gx   = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    raw->gy   = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    raw->gz   = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    return 0u;
}

void bsp_mpu6050_accel_mg(const mpu6050_raw_t *raw, int16_t *ax_mg, int16_t *ay_mg, int16_t *az_mg)
{
    if (raw == 0)
    {
        return;
    }

    /* ±2g 时 16384 LSB = 1000mg -> mg = raw * 1000 / 16384 = raw / 16.384 */
    if (ax_mg != 0)
    {
        *ax_mg = (int16_t)(((int32_t)raw->ax * 1000) / 16384);
    }
    if (ay_mg != 0)
    {
        *ay_mg = (int16_t)(((int32_t)raw->ay * 1000) / 16384);
    }
    if (az_mg != 0)
    {
        *az_mg = (int16_t)(((int32_t)raw->az * 1000) / 16384);
    }
}

int16_t bsp_mpu6050_temp_d10(const mpu6050_raw_t *raw)
{
    if (raw == 0)
    {
        return 0;
    }

    /* T(℃) = temp/340 + 36.53 -> 0.1℃ = temp*10/340 + 365 */
    return (int16_t)(((int32_t)raw->temp * 10) / 340 + 365);
}
