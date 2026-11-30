/**
  ******************************************************************************
  * @file    bsp_mpu6050.h
  * @brief   MPU6050 六轴姿态传感器驱动（I2C，地址 0x68）
  *
  * 接线（GY-521 模块）：
  *   VCC -> 3V3
  *   GND -> GND
  *   SCL -> PB6
  *   SDA -> PB7
  *   AD0 -> GND（地址 0x68）
  ******************************************************************************
  */
#ifndef BSP_MPU6050_H
#define BSP_MPU6050_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 7 位 I2C 地址（AD0 接 GND） */
#define MPU6050_ADDR          0x68u

/** 器件 ID（WHO_AM_I 寄存器应返回此值） */
#define MPU6050_WHO_AM_I_VAL  0x68u

/** 原始数据结构 */
typedef struct
{
    int16_t ax;   /**< 加速度 X，单位 LSB（±2g 时 16384 LSB/g） */
    int16_t ay;
    int16_t az;
    int16_t temp; /**< 温度原始值，T = temp/340 + 36.53 ℃ */
    int16_t gx;   /**< 角速度 X，±250dps 时 131 LSB/(°/s) */
    int16_t gy;
    int16_t gz;
} mpu6050_raw_t;

/**
  * @brief 初始化 MPU6050
  * @return 0 成功；1 未检测到器件；2 配置失败
  */
uint8_t bsp_mpu6050_init(void);

/**
  * @brief 读取 WHO_AM_I 寄存器
  * @return 寄存器值；通信失败返回 0
  */
uint8_t bsp_mpu6050_who_am_i(void);

/**
  * @brief 读取全部原始数据（一次突发读 14 字节）
  * @return 0 成功；非 0 通信失败
  */
uint8_t bsp_mpu6050_read_raw(mpu6050_raw_t *raw);

/**
  * @brief 换算加速度（单位 mg）
  */
void bsp_mpu6050_accel_mg(const mpu6050_raw_t *raw, int16_t *ax_mg, int16_t *ay_mg, int16_t *az_mg);

/**
  * @brief 换算温度（单位 0.1℃）
  */
int16_t bsp_mpu6050_temp_d10(const mpu6050_raw_t *raw);

#ifdef __cplusplus
}
#endif

#endif /* BSP_MPU6050_H */
