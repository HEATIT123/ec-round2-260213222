/**
  ******************************************************************************
  * @file    bsp_usb_cdc.c
  * @brief   USB CDC 传输层实现
  ******************************************************************************
  */
#include "bsp_usb_cdc.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

/* usb_device.c 中定义的全局 USB 设备句柄 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                   */
/* -------------------------------------------------------------------------- */

/** 上层注册的接收回调 */
static void (*s_rx_handler)(const uint8_t *buf, uint32_t len) = 0;

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

void bsp_usb_cdc_init(void)
{
    s_rx_handler = 0;

    /* CubeMX 生成的 USB 设备初始化（含 48MHz 时钟检查、CDC 类注册） */
    MX_USB_DEVICE_Init();
}

uint8_t bsp_usb_cdc_is_ready(void)
{
    /* 有些 CubeMX 版本没有 USBD_Configured，这里按 hUsbDeviceFS.dev_state 判断 */
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
    {
        return 1u;
    }

    return 0u;
}

uint8_t bsp_usb_cdc_send(const uint8_t *buf, uint16_t len)
{
    uint8_t rc;

    if ((buf == 0) || (len == 0u))
    {
        return 2u;
    }

    if (bsp_usb_cdc_is_ready() == 0u)
    {
        return 2u;
    }

    rc = CDC_Transmit_FS((uint8_t *)buf, len);

    if (rc == USBD_OK)
    {
        return 0u;
    }

    if (rc == USBD_BUSY)
    {
        return 1u;
    }

    return 2u;
}

void bsp_usb_cdc_set_rx_handler(void (*handler)(const uint8_t *buf, uint32_t len))
{
    s_rx_handler = handler;
}

void bsp_usb_cdc_on_receive(const uint8_t *buf, uint32_t len)
{
    if ((s_rx_handler != 0) && (buf != 0) && (len > 0u))
    {
        s_rx_handler(buf, len);
    }
}
