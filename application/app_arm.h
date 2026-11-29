/**
  ******************************************************************************
  * @file    app_arm.h
  * @brief   机械臂应用层：零位、方向、软限位、状态位（T3）
  *
  * 对应考核 T3「标定与限位保护」：
  *   1. 上电自动回零
  *   2. 零位 / 方向 / 软限位 参数化
  *   3. 越限钳位并置状态位
  *   4. 不输出超行程脉宽
  *
  * 与 bsp_pwm 的分工：
  *   bsp_pwm  负责「角度 -> 脉宽」的物理映射（含 500~2500us 硬钳位）
  *   app_arm  负责「逻辑角度 -> 物理角度」的方向与软限位
  ******************************************************************************
  */
#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* 关节编号（与 bsp_pwm.c 的通道映射表一致）                                  */
/* -------------------------------------------------------------------------- */

#define APP_ARM_JOINT_GRIPPER   0u   /**< CH0  PA0  夹爪   */
#define APP_ARM_JOINT_FOREARM   1u   /**< CH1  PA6  小臂   */
#define APP_ARM_JOINT_UPPER     2u   /**< CH2  PA7  大臂   */
#define APP_ARM_JOINT_BASE      3u   /**< CH3  PB0  底座   */
#define APP_ARM_JOINT_COUNT     4u

/* -------------------------------------------------------------------------- */
/* 状态位（与协议 0x10 的 status 字段对应）                                   */
/* -------------------------------------------------------------------------- */

#define APP_ARM_ST_AUTO         (1u << 0)  /**< 0=手动 1=自动 */
#define APP_ARM_ST_HOMING       (1u << 1)  /**< 正在回零 */
#define APP_ARM_ST_FAULT        (1u << 2)  /**< 故障态 */
#define APP_ARM_ST_MOVING       (1u << 3)  /**< 正在运动 */
#define APP_ARM_ST_I2C_FAIL     (1u << 4)  /**< I2C 传感器失效 */
#define APP_ARM_ST_CMD_TIMEOUT  (1u << 5)  /**< 指令超时 */

/* -------------------------------------------------------------------------- */
/* 单关节标定参数                                                             */
/* -------------------------------------------------------------------------- */

typedef struct
{
    int16_t zero_d10;   /**< 零位（逻辑角，单位 0.1 度） */
    int16_t min_d10;    /**< 软限位下限（逻辑角） */
    int16_t max_d10;    /**< 软限位上限（逻辑角） */
    int8_t  dir;        /**< 物理方向：+1 同向 / -1 反向 */

    /**
      * @brief 重力下垂补偿（逻辑角，0.1 度）
      *
      * SG90 保持力矩有限，承重关节在特定姿态下会被负载拽离目标角。
      * 若下垂量稳定可重复，可在此填入补偿值，输出时叠加。
      * 例：小臂总是下垂 5 度 -> 填 +50 或 -50（方向由实测决定）
      */
    int16_t bias_d10;
} app_arm_limit_t;

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 初始化机械臂应用层，并**上电自动回零**
  *
  * 回零 = 把每个关节输出到其标定零位对应的脉宽。
  * SG90 是绝对角度执行器，给出零位脉宽即完成寻零。
  */
void app_arm_init(void);

/**
  * @brief 设置某关节的标定参数（回零后调用可立即生效）
  */
void app_arm_set_limit(uint8_t joint, const app_arm_limit_t *lim);

/**
  * @brief 读取某关节的标定参数
  */
const app_arm_limit_t *app_arm_get_limit(uint8_t joint);

/**
  * @brief 设置某关节的目标逻辑角度
  * @return 1 表示超出行程、已钳位；0 表示正常
  */
uint8_t app_arm_set_angle(uint8_t joint, int16_t angle_d10);

/**
  * @brief 读取某关节当前逻辑角度
  */
int16_t app_arm_get_angle(uint8_t joint);

/**
  * @brief 读取某关节当前目标逻辑角度
  */
int16_t app_arm_get_target(uint8_t joint);

/**
  * @brief 读取状态位（APP_ARM_ST_xxx 的组合）
  */
uint8_t app_arm_get_status(void);

/**
  * @brief 读取钳位标志位图：bit n = 1 表示关节 n 曾被钳位
  */
uint8_t app_arm_get_clamp_flags(void);

/**
  * @brief 清除钳位标志与故障态
  */
void app_arm_clear_flags(void);

/**
  * @brief 是否已完成回零
  */
uint8_t app_arm_is_homed(void);

/**
  * @brief 软限位自检（T3 验收用）
  *
  * 对每个关节分别下发「超上限」和「超下限」的目标角，检查：
  *   1. app_arm_set_angle() 返回了钳位标志
  *   2. 实际角度被钳位在软限位边界
  *   3. 底层输出的脉宽不超过标定的安全范围
  *
  * @return 0 表示全部通过；否则为失败关节的位图（bit n = 关节 n 失败）
  *
  * @note 调用后各关节会回到零位
  */
uint8_t app_arm_selftest(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_ARM_H */
