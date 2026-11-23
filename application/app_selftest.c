/**
  ******************************************************************************
  * @file    app_selftest.c
  * @brief   T0 板级自检实现
  ******************************************************************************
  */
#include "app_selftest.h"
#include "bsp_uart.h"
#include "stm32f1xx_hal.h"
#include <stdio.h>

/** 上电后采集的复位原因 */
static app_reset_cause_t s_reset_cause = APP_RESET_UNKNOWN;

void app_selftest_init(void)
{
    uint32_t csr = RCC->CSR;

    /*
     * 注意：CSR 中的复位标志是"或"关系，多个标志可能同时置位。
     * 按优先级从"最具体"到"最笼统"判断。
     */
    if ((csr & RCC_CSR_IWDGRSTF) != 0u)
    {
        s_reset_cause = APP_RESET_IWDG;
    }
    else if ((csr & RCC_CSR_WWDGRSTF) != 0u)
    {
        s_reset_cause = APP_RESET_WWDG;
    }
    else if ((csr & RCC_CSR_SFTRSTF) != 0u)
    {
        s_reset_cause = APP_RESET_SOFTWARE;
    }
    else if ((csr & RCC_CSR_PINRSTF) != 0u)
    {
        s_reset_cause = APP_RESET_PIN;
    }
    else if ((csr & RCC_CSR_LPWRRSTF) != 0u)
    {
        s_reset_cause = APP_RESET_LOW_POWER;
    }
    else if ((csr & RCC_CSR_PORRSTF) != 0u)
    {
        s_reset_cause = APP_RESET_POWER_ON;
    }
    else
    {
        s_reset_cause = APP_RESET_UNKNOWN;
    }

    /* 清除复位标志，避免下次误判 */
    RCC->CSR |= RCC_CSR_RMVF;
}

app_reset_cause_t app_selftest_get_reset_cause(void)
{
    return s_reset_cause;
}

const char *app_selftest_reset_cause_str(app_reset_cause_t cause)
{
    switch (cause)
    {
        case APP_RESET_POWER_ON:  return "POWER_ON";
        case APP_RESET_PIN:       return "PIN(NRST)";
        case APP_RESET_SOFTWARE:  return "SOFTWARE";
        case APP_RESET_IWDG:      return "IWDG";
        case APP_RESET_WWDG:      return "WWDG";
        case APP_RESET_LOW_POWER: return "LOW_POWER";
        default:                  return "UNKNOWN";
    }
}

void app_selftest_print(void)
{
    /*
     * 注意：这里刻意不使用 printf。
     *
     * newlib 的 printf 依赖堆分配（_sbrk），在没有配置 heap 的裸机环境里
     * 可能直接卡死。因此自检信息改用 bsp_uart_puts 直接输出，
     * 只打印固定文本，不依赖任何标准库。
     *
     * 如需打印数值，用 bsp_uart_put_u32() 手动转换。
     */
    const char *cause = app_selftest_reset_cause_str(s_reset_cause);

    bsp_uart_puts("\r\n[BOOT] ");
    bsp_uart_puts(APP_PROJECT_NAME);
    bsp_uart_puts(" v");
    bsp_uart_puts(APP_VERSION_STR);
    bsp_uart_puts(" reset=");
    bsp_uart_puts(cause);
    bsp_uart_puts("\r\n");

    bsp_uart_puts("[CLK] sysclk=");
    bsp_uart_put_u32(HAL_RCC_GetSysClockFreq());
    bsp_uart_puts("Hz hclk=");
    bsp_uart_put_u32(HAL_RCC_GetHCLKFreq());
    bsp_uart_puts("Hz pclk1=");
    bsp_uart_put_u32(HAL_RCC_GetPCLK1Freq());
    bsp_uart_puts("Hz pclk2=");
    bsp_uart_put_u32(HAL_RCC_GetPCLK2Freq());
    bsp_uart_puts("Hz\r\n");
}
