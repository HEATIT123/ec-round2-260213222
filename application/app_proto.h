/**
  ******************************************************************************
  * @file    app_proto.h
  * @brief   协议应用层：收发调度、消息分发、超时与状态位（T5a）
  *
  * 依赖关系：
  *     app_proto  ← 应用逻辑（本文件）
  *        ↓
  *     protocol   ← 帧格式、CRC8、解析器（与传输层无关）
  *        ↓
  *     bsp_usb_cdc ← 只搬字节
  ******************************************************************************
  */
#ifndef APP_PROTO_H
#define APP_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 状态上报周期（毫秒）。20ms = 50Hz，协议要求 20~50Hz 的上限，界面更流畅 */
#define APP_PROTO_REPORT_PERIOD_MS   20u

/** 指令超时（毫秒）。协议要求连续 3 秒未收到 0x20 则置位 */
#define APP_PROTO_CMD_TIMEOUT_MS     3000u

/** 心跳超时（毫秒） */
#define APP_PROTO_HB_TIMEOUT_MS      3000u

/**
  * @brief 初始化协议层：注册接收回调、复位内部状态
  */
void app_proto_init(void);

/**
  * @brief 主循环轮询：到周期就上报 0x10，并检查超时
  */
void app_proto_poll(void);

/**
  * @brief 当前是否处于故障态（急停或 I2C 失效）
  */
uint8_t app_proto_is_fault(void);

/**
  * @brief 当前工作模式
  * @return 0 手动 / 1 自动 / 2 回零
  */
uint8_t app_proto_get_mode(void);

/**
  * @brief 主动置位某个状态位（供其它模块调用，例如 I2C 失效）
  */
void app_proto_set_status_bit(uint8_t bit, uint8_t on);

/**
  * @brief 设置末端俯仰角（T4 完成后由姿态模块调用，单位 0.1 度）
  */
void app_proto_set_pitch(int16_t pitch_d10);

#ifdef __cplusplus
}
#endif

#endif /* APP_PROTO_H */
