/**
  ******************************************************************************
  * @file    bsp_usb_cdc.h
  * @brief   USB CDC 传输层（只负责搬字节，不认识协议内容）
  *
  * 任务书 4.2 要求：
  *   同一条协议帧，在 CDC 上是变长字节流，在 Custom HID 上是 64 字节报告，
  *   解析代码只能写一份。传输层各自独立成文件，实现同一组发送与轮询接口。
  *
  * 本文件即为 CDC 侧的传输层实现。
  * 将来做 T5b（Custom HID）时，只需再写一个 bsp_usb_hid.c，
  * 提供同名的 send / receive 接口即可，protocol.c 与 app_proto.c 一行不改。
  ******************************************************************************
  */
#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief 初始化 USB 设备（CDC 类）
  */
void bsp_usb_cdc_init(void);

/**
  * @brief 是否已枚举完成、可以发送
  * @return 1 已连接，0 未连接
  */
uint8_t bsp_usb_cdc_is_ready(void);

/**
  * @brief 发送一段数据
  * @return 0 成功；1 忙（上一次还没发完）；2 未连接
  */
uint8_t bsp_usb_cdc_send(const uint8_t *buf, uint16_t len);

/**
  * @brief 注册接收回调
  *
  * 传输层收到数据后原样交给上层，不做任何协议解析。
  */
void bsp_usb_cdc_set_rx_handler(void (*handler)(const uint8_t *buf, uint32_t len));

/**
  * @brief 由 CDC_Receive_FS 调用，把收到的数据转交给上层
  * @note  仅供 usbd_cdc_if.c 使用
  */
void bsp_usb_cdc_on_receive(const uint8_t *buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_USB_CDC_H */
