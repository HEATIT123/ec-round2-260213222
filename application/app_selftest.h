/**
  ******************************************************************************
  * @file    app_selftest.h
  * @brief   T0 板级自检：复位原因、时钟频率、工程信息打印
  ******************************************************************************
  */
#ifndef APP_SELFTEST_H
#define APP_SELFTEST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 工程名（打印到串口，方便确认烧的是哪一版） */
#define APP_PROJECT_NAME   "arm1"
/** 固件版本 */
#define APP_VERSION_STR    "0.1.0"

/** 复位原因 */
typedef enum
{
    APP_RESET_UNKNOWN = 0,   /**< 无法识别 */
    APP_RESET_POWER_ON,      /**< 上电复位 */
    APP_RESET_PIN,           /**< NRST 引脚复位 */
    APP_RESET_SOFTWARE,      /**< 软件复位 */
    APP_RESET_IWDG,          /**< 独立看门狗 */
    APP_RESET_WWDG,          /**< 窗口看门狗 */
    APP_RESET_LOW_POWER      /**< 低功耗唤醒 */
} app_reset_cause_t;

/**
  * @brief 采集复位原因（必须在其它模块清标志之前调用）
  *
  * 建议在 main() 里 HAL_Init() 之后立刻调用。
  */
void app_selftest_init(void);

/**
  * @brief 读取已采集的复位原因
  */
app_reset_cause_t app_selftest_get_reset_cause(void);

/**
  * @brief 复位原因转字符串
  */
const char *app_selftest_reset_cause_str(app_reset_cause_t cause);

/**
  * @brief 打印一行自检信息
  *
  * 输出格式：项目名 / 版本 / 系统时钟 / 总线时钟 / 复位原因
  */
void app_selftest_print(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SELFTEST_H */
