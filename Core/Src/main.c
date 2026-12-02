/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_uart.h"
#include "bsp_led.h"
#include "bsp_key.h"
#include "bsp_pwm.h"
#include "app_selftest.h"
#include "app_arm.h"
#include "app_proto.h"
#include "app_attitude.h"
#include "app_motion.h"
#include "bsp_usb_cdc.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/**
  * @brief 是否启用调试串口
  *
  * 0 = 完全不初始化串口、不输出任何内容（纯 LED/PWM 最小固件）
  * 1 = 正常输出自检信息
  *
  * 诊断用：如果 0 能正常跑、1 卡住，就说明问题在串口。
  */
#define APP_ENABLE_UART   1

/**
  * @brief 舵机扫掠演示
  *
  * 1 = 主循环让 CH0 在 -90°~+90° 之间来回扫（脉宽 500~2500us），
  *     用于直观确认 PWM 输出与舵机是否工作。
  * 0 = 只闪 LED，不动舵机。
  */
#define APP_SERVO_SWEEP   0

/**
  * @brief 按键引脚诊断模式
  *
  * 1 = 主循环只做一件事：把 PA4 的电平**直接**显示在 LED 上
  *       PA4 读到低 -> LED 常亮
  *       PA4 读到高 -> LED 熄灭
  *     用于确认"PA4 这个引脚到底有没有被外部拉低"。
  * 0 = 正常功能
  */
/**
  * @brief 机械臂试动幅度（单位 0.1 度）
  *
  * 200 = ±20 度（脉宽约 1000~2000us）
  * 调试时按机械结构实际行程调整，宁小勿大：
  *   300 = ±30 度
  *   100 = ±10 度（最保守）
  */
#define APP_SWEEP_HALF_D10  200

/**
  * @brief 串口调参模式（用于标定每个关节的行程）

  * 1 = 开启：主循环只处理串口命令，不自动摆动。
  *     可在串口助手（115200 8N1）中输入：
  *       p            打印五路当前脉宽
  *       0 1500       把 CH0 设为 1500us
  *       4 1200       把 CH4 设为 1200us
  *       help         显示帮助
  * 0 = 关闭，恢复单轴轮流测试
  */
#define APP_TUNE_MODE       0

/* T3 软限位自检
 *   0 = 上电只回零，然后静止（日常开发用）
 *   1 = 上电依次测试四关节钳位并串口打印 PASS/FAIL（答辩/演示用）
 */
#define APP_T3_SELFTEST      0

#define APP_KEY_DEBUG     0

/**
  * @brief 极简自检模式
  *
  * 1 = 只做一件事：配置 LED 并循环翻转，不初始化任何其它外设。
  *     用于确认"芯片到底有没有在执行我们的代码"。
  * 0 = 正常功能
  */
#define APP_MINIMAL_TEST  0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static uint16_t s_key_light  = 0u;   /* 扫掠模式下的按键反馈计数 */
static uint32_t s_key_until  = 0u;   /* 空闲模式下 LED 常亮的截止时刻（tick） */

#if (APP_SERVO_SWEEP != 0)
static int16_t  s_sweep_angle_d10 __attribute__((unused)) = 0;    /* 扫掠当前角度（0.1 度） */
static int8_t   s_sweep_dir       __attribute__((unused)) = 1;    /* +1 增大 / -1 减小 */
static uint16_t s_tick            __attribute__((unused)) = 0u;   /* 闪烁计数器 */
static uint8_t  s_active_ch       __attribute__((unused)) = 0u;   /* 当前测试的通道 */
static uint16_t s_active_tick     __attribute__((unused)) = 0u;   /* 通道切换计时 */
#endif
/* 调参模式的命令缓冲 */
#if (APP_TUNE_MODE != 0)
static char    s_cmd[24];
static uint8_t s_cmd_len = 0u;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
/**
  * @brief 进度指示：点亮第 step 个 LED 作为"程序跑到第几步"的标记
  *
  * step = 0 全灭；1~4 依次点亮 PC13 / PB12 / PB13 / PB14。
  * 卡住时数一下亮几个灯，就知道停在哪一步。
  */
static void app_progress(uint8_t step) __attribute__((unused));
/* -------------------------------------------------------------------------- */
/* 串口调参模式（标定用）                                                     */
/* -------------------------------------------------------------------------- */
#if (APP_TUNE_MODE != 0)

/** 打印五路当前脉宽 */
static void tune_print(void)
{
    uint8_t ch;

    for (ch = 0u; ch < BSP_PWM_CH_COUNT; ch++)
    {
        bsp_uart_puts("  CH");
        bsp_uart_putc((uint8_t)('0' + ch));
        bsp_uart_puts(" = ");
        bsp_uart_put_u32((uint32_t)bsp_pwm_get_pulse_us(ch));
        bsp_uart_puts(" us\r\n");
    }
}

/** 打印帮助 */
static void tune_help(void)
{
    bsp_uart_puts("\r\n=== tune commands ===\r\n");
    bsp_uart_puts("  p            print all channels\r\n");
    bsp_uart_puts("  <ch> <us>    set channel (0-4) pulse in us\r\n");
    bsp_uart_puts("               e.g.  0 1500\r\n");
    bsp_uart_puts("  help         show this\r\n");
    bsp_uart_puts("=====================\r\n");
    tune_print();
}

/** 解析并执行一条命令 */
static void tune_exec(const char *s)
{
    uint8_t ch;
    int32_t us = 0;
    uint8_t neg = 0u;

    while (*s == ' ')
    {
        s++;
    }

    if ((*s == 'p') || (*s == 'P'))
    {
        tune_print();
        return;
    }

    if ((*s == 'h') || (*s == 'H'))
    {
        tune_help();
        return;
    }

    if ((*s < '0') || (*s > '9'))
    {
        bsp_uart_puts("? unknown command (type help)\r\n");
        return;
    }

    ch = (uint8_t)(*s - '0');
    s++;

    while (*s == ' ')
    {
        s++;
    }

    if (*s == '-')
    {
        neg = 1u;
        s++;
    }

    while ((*s >= '0') && (*s <= '9'))
    {
        us = (us * 10) + (int32_t)(*s - '0');
        s++;
    }

    if (neg != 0u)
    {
        us = -us;
    }

    if (ch >= BSP_PWM_CH_COUNT)
    {
        bsp_uart_puts("? channel out of range (0-4)\r\n");
        return;
    }

    if (us < 500)
    {
        us = 500;
    }
    else if (us > 2500)
    {
        us = 2500;
    }

    bsp_pwm_set_pulse_us(ch, (uint16_t)us);

    bsp_uart_puts("  CH");
    bsp_uart_putc((uint8_t)('0' + ch));
    bsp_uart_puts(" <- ");
    bsp_uart_put_u32((uint32_t)us);
    bsp_uart_puts(" us\r\n");
}

/** 轮询串口，收到一行就执行 */
static void tune_poll(void)
{
    int16_t c;

    while ((c = bsp_uart_getc()) >= 0)
    {
        if ((c == '\r') || (c == '\n'))
        {
            if (s_cmd_len > 0u)
            {
                s_cmd[s_cmd_len] = '\0';
                bsp_uart_puts("\r\n");
                tune_exec(s_cmd);
                s_cmd_len = 0u;
            }
        }
        else if (s_cmd_len < (uint8_t)(sizeof(s_cmd) - 1u))
        {
            s_cmd[s_cmd_len] = (char)c;
            s_cmd_len++;
            bsp_uart_putc((uint8_t)c);   /* 回显 */
        }
    }
}

#endif /* APP_TUNE_MODE */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /*
   * 重新启用 SWD 调试口。
   *
   * CubeMX 当前把 SYS -> Debug 配成了 No_Debug，HAL_MspInit() 会在
   * HAL_Init() 内部调用 __HAL_AFIO_REMAP_SWJ_DISABLE()，把 PA13/PA14
   * 变成普通 GPIO，导致烧录一次后就再也连不上调试器。
   *
   * 这里在 HAL_Init() 之后立刻改回"关 JTAG、开 SWD"，
   * 保证 PA13/PA14 一直是 SWDIO/SWCLK。
   *
   * 后续在 CubeMX 里把 SYS -> Debug 改成 Serial Wire 后，这段可以删掉。
   */
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  /* 尽早采集复位原因（必须在其它模块清 RCC_CSR 标志之前） */
  app_selftest_init();

#if (APP_MINIMAL_TEST != 0)
  /*
   * 极简自检：在配置系统时钟之前就把 LED 点亮。
   * 如果这里灯能亮，说明 HAL_Init() 之后的代码确实在跑；
   * 若随后灯不再变化，则问题出在 SystemClock_Config() 或之后的代码。
   */
  bsp_led_init();
  bsp_led_on();
#endif
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
#if (APP_MINIMAL_TEST != 0)
  /*
   * 极简自检（暴力版）：
   * 把 GPIOA / GPIOB / GPIOC 的全部 16 个引脚都配成推挽输出，
   * 然后整体翻转。这样无论板载 LED 接在哪个引脚上，都能看到闪烁。
   */
  {
    GPIO_InitTypeDef gpio_all = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio_all.Pin   = 0xFFFFu;
    gpio_all.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_all.Pull  = GPIO_NOPULL;
    gpio_all.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOA, &gpio_all);
    HAL_GPIO_Init(GPIOB, &gpio_all);
    HAL_GPIO_Init(GPIOC, &gpio_all);
  }
#else
  /* ================= 分步自检（进度灯） =================
   * 每完成一步点亮一个 LED，卡住时数亮灯数量即可定位。
   *   1 个灯 = LED 初始化完成
   *   2 个灯 = 串口初始化完成
   *   3 个灯 = 自检打印完成
   *   4 个灯 = 按键 + PWM 初始化完成
   *   4 个灯闪烁 = 已进入主循环，全部正常
   */
  bsp_led_init();
  app_progress(1u);

#if (APP_ENABLE_UART != 0)
  bsp_uart_init();
  app_progress(2u);

  app_selftest_print();
  app_progress(3u);
#endif

  bsp_key_init();
  bsp_pwm_init();
  app_progress(4u);

  /* ---- T3：上电自动回零（输出各关节零位脉宽）---- */
  app_arm_init();

#if (APP_T3_SELFTEST != 0)
  /* ---- T3 自检：验证软限位钳位与状态位 ---- */
  {
    uint8_t t3_fail = app_arm_selftest();
#if (APP_ENABLE_UART != 0)
    if (t3_fail == 0u)
    {
      bsp_uart_puts("[T3] limit selftest PASS\r\n");
    }
    else
    {
      bsp_uart_puts("[T3] limit selftest FAIL mask=0x");
      bsp_uart_put_u32(t3_fail);
      bsp_uart_puts("\r\n");
    }
#endif
  }
#endif

  /* ---- T5a：USB CDC + 协议层 ---- */
  bsp_usb_cdc_init();
  app_proto_init();

  /* ---- T4：MPU6050 姿态检测 ---- */
  {
    uint8_t att_rc = app_attitude_init();
#if (APP_ENABLE_UART != 0)
    if (att_rc == 0u)
    {
      bsp_uart_puts("[T4] MPU6050 ok\r\n");
    }
    else
    {
      bsp_uart_puts("[T4] MPU6050 init failed, code=");
      bsp_uart_put_u32(att_rc);
      bsp_uart_puts("\r\n");
    }
#endif
  }

#if (APP_ENABLE_UART != 0)
  bsp_uart_puts("[PWM] ch0=");
  bsp_uart_put_u32(bsp_pwm_get_pulse_us(0u));
  bsp_uart_puts("us ch1=");
  bsp_uart_put_u32(bsp_pwm_get_pulse_us(1u));
  bsp_uart_puts("us ch2=");
  bsp_uart_put_u32(bsp_pwm_get_pulse_us(2u));
  bsp_uart_puts("us ch3=");
  bsp_uart_put_u32(bsp_pwm_get_pulse_us(3u));
  bsp_uart_puts("us\r\n");
#endif
#endif /* APP_MINIMAL_TEST */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* ---- T5a：协议层轮询（周期上报 0x10、超时检查）---- */
    /* ---- T4：姿态采样，并把 pitch 与传感器状态送到协议层 ---- */
    /* ---- T2：插补推进（200Hz）---- */
    app_motion_poll();

    app_attitude_poll();
    app_proto_set_pitch(app_attitude_get_pitch_d10());
    {
        uint8_t att_bad = (app_attitude_is_valid() == 0u) ? 1u : 0u;

        /* 协议 6 节：I2C 读失败 -> 1 秒内停止运动，置位 bit4 与 bit2 */
        app_proto_set_status_bit(4u, att_bad);
        app_proto_set_status_bit(2u, att_bad);

        if (att_bad != 0u)
        {
            app_motion_stop();
        }
    }

    app_proto_poll();

#if (APP_TUNE_MODE != 0)
    /* ---- 串口调参模式：高频率轮询，避免 115200 下 RX 溢出丢字符 ---- */
    tune_poll();
    tune_poll();
    tune_poll();
#elif (APP_KEY_DEBUG != 0)
    /* ---- 按键引脚诊断：PA4 电平直接映射到 LED ----
     * PA4 = 低 -> LED 常亮；PA4 = 高 -> LED 熄灭。
     * 短接 A4 到 GND 时 LED 应立刻亮，松开立刻灭。
     */
    if (bsp_key_raw() != 0u)
    {
      bsp_led_on();
    }
    else
    {
      bsp_led_off();
    }

    for (volatile uint32_t i = 0u; i < 8000u; i++)
    {
      __asm volatile ("nop");
    }
#elif (APP_MINIMAL_TEST != 0)
    /* ---- 分阶段闪烁：定位 LED 接在哪一组 GPIO ----
     * 阶段 1 = GPIOA，阶段 2 = GPIOB，阶段 3 = GPIOC，
     * 每段闪烁 3 秒，段间停顿 2 秒，然后循环。
     */
    {
      static uint8_t s_phase = 0u;
      uint32_t n;

      for (n = 0u; n < 6u; n++)   /* 每段翻转 6 次 ≈ 3 秒 */
      {
        if (s_phase == 0u)
        {
          HAL_GPIO_TogglePin(GPIOA, 0xFFFFu);
        }
        else if (s_phase == 1u)
        {
          HAL_GPIO_TogglePin(GPIOB, 0xFFFFu);
        }
        else
        {
          HAL_GPIO_TogglePin(GPIOC, 0xFFFFu);
        }

        for (volatile uint32_t i = 0u; i < 200000u; i++)
        {
          __asm volatile ("nop");
        }
      }

      /* 段间停顿 2 秒 */
      for (volatile uint32_t i = 0u; i < 2000000u; i++)
      {
        __asm volatile ("nop");
      }

      s_phase++;
      if (s_phase >= 3u)
      {
        s_phase = 0u;
      }
    }
#elif (APP_SERVO_SWEEP != 0)
    /* ---- 单轴轮流测试（用于标定与安全检查）----
     *
     * 同一时刻只有一个关节在动，其余保持 1500us 中位，
     * 每 6 秒切换到下一个通道，循环。
     *
     * 用途：
     *   1. 明确"通道号 <-> 实际关节"的对应关系
     *   2. 逐个确认每个关节的安全行程，避免同时动作撞结构
     *
     * 幅度由 APP_SWEEP_HALF_D10 控制（单位 0.1 度，200 = ±20 度）
     * 通道映射：CH0=PA0  CH1=PA6  CH2=PA7  CH3=PB0  CH4=PB1
     */
    {
      uint8_t ch;

      /* 切换计时：约 1.1ms/次，5400 次约 6 秒 */
      s_active_tick++;
      if (s_active_tick >= 730u)
      {
        s_active_tick = 0u;
        s_active_ch   = (uint8_t)((s_active_ch + 1u) % BSP_PWM_CH_COUNT);

#if (APP_ENABLE_UART != 0)
        bsp_uart_puts("[TEST] CH");
        bsp_uart_putc((uint8_t)('0' + s_active_ch));
        bsp_uart_puts(" active\r\n");
#endif
      }

      /* 只有当前通道跟随扫掠角，其余保持中位 */
      for (ch = 0u; ch < BSP_PWM_CH_COUNT; ch++)
      {
        if (ch == s_active_ch)
        {
          (void)app_arm_set_angle(ch, s_sweep_angle_d10);
        }
        else
        {
          (void)app_arm_set_angle(ch, 0);
        }
      }
    }

    s_sweep_angle_d10 = (int16_t)(s_sweep_angle_d10 + (int16_t)(s_sweep_dir * 5));

    if (s_sweep_angle_d10 >= APP_SWEEP_HALF_D10)
    {
      s_sweep_angle_d10 = APP_SWEEP_HALF_D10;
      s_sweep_dir = -1;
    }
    else if (s_sweep_angle_d10 <= (-APP_SWEEP_HALF_D10))
    {
      s_sweep_angle_d10 = (int16_t)(-APP_SWEEP_HALF_D10);
      s_sweep_dir = 1;
    }

    /* 约 8.2ms 软件延时 @ 72MHz：0.5°/8.2ms ≈ 61°/s，降低惯性避免舵机被拽离目标角 */
    for (volatile uint32_t i = 0u; i < 60000u; i++)
    {
      __asm volatile ("nop");
    }

    /* 每 50 步翻转一次 LED（约 1Hz）；按键反馈期间改为常亮 */
    if (s_key_light > 0u)
    {
      s_key_light--;
      bsp_led_on();
    }
    else
    {
      s_tick++;
      if (s_tick >= 450u)
      {
        s_tick = 0u;
        bsp_led_toggle();
      }
    }
#else
    /* ---- 空闲：LED 1Hz 闪烁（非阻塞，不影响协议轮询）---- */
    {
      static uint32_t s_led_tick = 0u;
      uint32_t        now_tick   = HAL_GetTick();

      if ((int32_t)(s_key_until - now_tick) > 0)
      {
        /* 按键反馈：常亮 3 秒，最容易辨认 */
        bsp_led_on();
      }
      else if ((uint32_t)(now_tick - s_led_tick) >= 500u)
      {
        s_led_tick = now_tick;
        bsp_led_toggle();
      }
    }
#endif

    /* ---- T0：按键反馈（按下后 LED 常亮约 1 秒，肉眼可辨） ---- */
    if (bsp_key_pressed() != 0u)
    {
      s_key_light = 900u;   /* 约 1 秒（900 次 × 约 1.1ms @ 72MHz） */
      s_key_until = HAL_GetTick() + 3000u;   /* 空闲模式：常亮 3 秒 */
      bsp_led_on();
#if (APP_ENABLE_UART != 0)
      bsp_uart_puts("[KEY] pressed\r\n");
#endif
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void app_progress(uint8_t step)
{
  /* 低电平点亮；按顺序点亮，后一步不会熄灭前一步 */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, (step >= 1u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, (step >= 2u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, (step >= 3u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, (step >= 4u) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
