# arm1 — CVIR 电控组二轮考核 · 四自由度舵机机械臂控制固件

> 目标芯片：**STM32F103C8T6**（野火 EBF C4B 核心板）
> 构建方式：**STM32CubeMX + CMake + arm-none-eabi-gcc**
> AI 使用记录见 [AI.MD](AI.MD)

---

## 一、快速开始

### 1. 环境要求

| 工具 | 版本 | 用途 |
|---|---|---|
| **STM32CubeMX** | 6.18.1 | 生成工程与时钟配置 |
| **CMake** | ≥ 3.22（实测 4.4.4） | 构建系统 |
| **Ninja** | 1.13.2 | 构建器 |
| **arm-none-eabi-gcc** | 14.2.1（Arm GNU Toolchain 14.2.Rel1） | 交叉编译 |
| **pyOCD** | 0.46.0 | 烧录 / 调试 |
| **ST-Link V2** | 固件 V2J48M7 | 调试器 |

HAL 固件包：`STM32Cube_FW_F1_V1.8.7`

### 2. 构建

```bash
# Debug
cmake --preset Debug
cmake --build --preset Debug

# Release（-O2）
cmake --preset Release
cmake --build --preset Release
```

产物：`build/Debug/arm1.elf`、`build/Release/arm1.elf`

### 3. 烧录

```bash
# BOOT0 跳线帽 → BOOT0 ↔ 3V3，按 RESET
pyocd flash -t stm32f103c8 build/Debug/arm1.elf
# 跳线帽 → GND ↔ BOOT0，再按 RESET 运行
```

---

## 二、任务完成情况

| 任务 | 内容 | 状态 |
|---|---|---|
| **T0** | 复位原因、时钟打印、LED 1Hz、按键翻转 | ✅ 已完成 |
| **T1** | 5 路独立 50Hz PWM、500~2500µs、0.5µs 分辨率、角度→脉宽映射 | ✅ 已完成 |
| T2 | 多轴联动插补（梯形/S 曲线，≥200Hz） | ⬜ 待做 |
| T3 | 上电自动回零、软限位、状态位 | ⬜ 待做 |
| T4 | MPU6050 I2C 姿态检测 | ⬜ 待做 |
| T5a | USB CDC 状态上报（0x10，20~50Hz） | 🟡 进行中 |

---

## 三、接线表

### 3.1 舵机供电（独立电源）

| 项目 | 连接 |
|---|---|
| 舵机 **红线**（VCC） | DCP3512 四路电源模块 · **绿色组 5V** |
| 舵机 **棕线**（GND） | DCP3512 · **绿色组 GND** |
| **共地线** | DCP3512 GND ↔ STM32 GND（**仅此一处**） |
| DCP3512 输入 | 12V 适配器 |

> ⚠️ **禁止从主板 5V / 3.3V 引脚取电驱动舵机**（任务书 1.5 红线要求）。
> ⚠️ 上电顺序：共地 → 舵机电源 → 主控；断电顺序相反。

### 3.2 PWM 信号

| 协议关节 | PWM 通道 | 引脚 | 定时器 | 实际关节 |
|---|---|---|---|---|
| q1（底座） | CH4 | **PB1** | TIM3_CH4 | 底座旋转 |
| q2（肩） | CH2 | **PA7** | TIM3_CH2 | 大臂 |
| q3（肘） | CH1 | **PA6** | TIM3_CH1 | 小臂 |
| q4（夹爪） | CH0 | **PA0** | TIM2_CH1 | 夹爪 |
| —（扩展） | CH3 | **PB0** | TIM3_CH3 | 腕部（固定在预设角度） |

> 📌 **不使用 PA1/PA2/PA3**：实测这三个引脚被板载电路占用，PWM 波形异常
> （PA1 无输出、PA2/PA3 输出畸变导致舵机持续单向旋转）。

### 3.3 其它接口

| 功能 | 引脚 | 说明 |
|---|---|---|
| 调试串口 TX/RX | **PA9 / PA10** | USART1，115200 8N1 |
| 用户 LED | **PB12**（外接） | 高电平点亮 |
| 按键 | **PA4** | 上拉输入，按下为低 |
| SWD 调试 | **PA13 / PA14** | 保留，**勿复用** |
| USB Device | **PA11 / PA12** | USB 2.0 FS（CDC） |
| I²C1 | **PB6 / PB7** | 400kHz，接 MPU6050（T4） |

---

## 四、PWM 参数

| 项 | 值 |
|---|---|
| 计数频率 | **2 MHz**（1 tick = 0.5 µs） |
| PWM 频率 | **50 Hz**（ARR = 39999） |
| 脉宽范围 | **500 ~ 2500 µs**（软件硬钳位） |
| 角度单位 | 0.1°（`int16_t`） |
| 分辨率 | 0.5 µs（优于考核要求的 1 µs） |

预分频按 `HAL_RCC_GetPCLK1Freq()` **动态计算**，因此 8MHz（HSI）与 72MHz（HSE+PLL）下都能得到准确 50Hz。

### 角度映射

每个通道有独立标定参数：

```c
typedef struct {
    uint16_t min_pulse_us;   /* 对应 min_angle */
    uint16_t max_pulse_us;   /* 对应 max_angle */
    int16_t  min_angle_d10;  /* 单位 0.1° */
    int16_t  max_angle_d10;
} bsp_pwm_cal_t;

bsp_pwm_cal_t cal = { 500, 2500, -900, 900 };
bsp_pwm_set_cal(0u, &cal);
```

---

## 五、工程结构

```
arm1/
├── CMakeLists.txt          # 根构建脚本（新增源文件在此注册）
├── CMakePresets.json       # Debug / Release 预设
├── arm1.ioc                # CubeMX 工程文件（必须提交）
├── AI.MD                   # AI 使用记录（考核要求）
├── Core/                   # CubeMX 生成，勿改 USER CODE 之外
├── Drivers/                # HAL 库 + CMSIS
├── Middlewares/            # USB Device 库
├── USB_DEVICE/             # USB 设备类配置
├── bsp/                    # 板级支持包
│   ├── bsp_pwm.c/.h        #   5 路舵机 PWM（TIM2 + TIM3）
│   ├── bsp_led.c/.h        #   LED
│   ├── bsp_key.c/.h        #   按键（连续采样消抖）
│   └── bsp_uart.c/.h       #   调试串口
└── application/
    └── app_selftest.c/.h   #   T0 自检
```

---

## 六、协议实现说明（T5a）

依据《任务书》附件一《通讯协议 V1.0》。

### 6.1 帧结构

```
A5 | type | N | payload[N] | CRC8
```

- 多字节 **小端序**
- 角度单位 **0.1°**，`int16_t`
- CRC8：poly `0x07`、init `0x00`、不反射、不输出异或
- 计算范围：帧头 ~ 载荷末尾（不含 CRC 自身）

### 6.2 消息类型

| 类型 | 名称 | 方向 | 载荷 |
|---|---|---|---|
| 0x10 | 状态上报 | 设备→上位机 | 19B（4 实际角 + 4 目标角 + pitch + status） |
| 0x20 | 目标角度 | 上位机→设备 | 11B（4 目标角 + 时长 + 曲线） |
| 0x21 | 模式切换 | 上位机→设备 | 1B |
| 0x22 | 急停 | 上位机→设备 | 1B |
| 0x23 | 心跳 | 双向 | 1B |
| 0x24 | 版本查询 | 双向 | 2B |

### 6.3 status 位

```
bit0  0=手动 1=自动      bit1  正在回零
bit2  故障态             bit3  正在运动
bit4  I²C 失效           bit5  指令超时
```

### 6.4 分层设计

```
protocol（协议层）   ← CRC8、帧解析、帧构造，与传输层无关
      ↑
传输层（CDC / 未来 HID）  ← 只负责字节搬运
      ↑
应用层（关节状态、目标角、软限位）
```

**协议解析代码只写一份**，将来切换 CDC ↔ Custom HID 不改协议层（任务书 4.2 要求）。

### 6.5 USB 标识

| 链路 | VID | PID |
|---|---|---|
| CDC | 0x0483 | 0x5740 |
| Custom HID | 0x0483 | 0x0123 |

---

## 七、上电行为

1. 串口打印自检信息：

```
[BOOT] arm1 v0.1.0 reset=PIN(NRST)
[CLK] sysclk=72000000Hz hclk=72000000Hz pclk1=36000000Hz pclk2=72000000Hz
[PWM] ch0=1000us ch1=1500us ch2=2000us ch3=2500us
```

2. LED 以 **1Hz** 闪烁
3. 按住 A4 到 GND：LED 常亮约 1 秒
4. 舵机按当前模式动作（见下方调试开关）

### 调试开关（`Core/Src/main.c`）

| 宏 | 作用 |
|---|---|
| `APP_ENABLE_UART` | 是否输出自检信息 |
| `APP_SERVO_SWEEP` | 单轴轮流测试（每 6 秒换一个关节） |
| `APP_TUNE_MODE` | 串口命令调参模式（用于标定） |
| `APP_KEY_DEBUG` | 按键引脚诊断 |
| `APP_SWEEP_HALF_D10` | 试动幅度（单位 0.1°，默认 200 = ±20°） |

**调参模式命令**（串口 115200）：

```
p            打印五路当前脉宽
0 1500       把 CH0 设为 1500µs
4 1200       把 CH4 设为 1200µs
help         帮助
```

---

## 八、代码规范

- **C17**（`CMAKE_C_STANDARD 17`）
- 源文件 UTF-8 **无 BOM**
- `-Wall -Wextra`，当前**零警告**
- 头文件唯一 `#ifndef BSP_XXX_H` 保护
- 只用 `stdint.h` 定长类型
- 新增 `.c` 必须在根 `CMakeLists.txt` 的 `target_sources()` 注册
- 所有改动限制在 `USER CODE` 区或独立的 `bsp/`、`application/` 目录内

---

## 九、已知问题与注意事项

| # | 问题 | 处理 |
|---|---|---|
| 1 | PA1~PA3 被板载电路占用，PWM 异常 | 改用 TIM3 通道（PA6/PA7/PB0/PB1） |
| 2 | 本板 `HAL_GetTick()` 不递增 | 所有超时改为纯计数；延时用软件空转或硬件定时器 |
| 3 | CubeMX 默认 `SYS → No Debug` 会关闭 SWD | 必须在 `.ioc` 中设为 **Serial Wire** |
| 4 | ST-Link 不给目标板供电 | 板子须独立 Type-C 供电 |
| 5 | 共地线断开会导致舵机剧烈抖动 | 共地线先接后断，禁止带电插拔 |
| 6 | 电源模块自带 12V 输出 | 禁止接舵机，只能用绿色 5V 组 |
