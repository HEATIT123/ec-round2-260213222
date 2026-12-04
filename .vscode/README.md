# VS Code 调试与构建配置

本目录供 VS Code + Cortex-Debug 使用，与 `CMakePresets.json` 配套。

## 依赖

| 组件 | 版本 | 用途 |
|---|---|---|
| arm-none-eabi-gcc | 14.2.1 | 交叉编译 |
| CMake | 4.4.4 | 构建系统 |
| Ninja | 随 CMake/CLT 安装 | 生成器 |
| pyOCD | 0.46.0 | 烧录与调试服务 |
| VS Code 扩展 | `ms-vscode.cmake-tools`、`marus25.cortex-debug` | 集成 |

## 快捷键

| 操作 | 方式 |
|---|---|
| 配置工程 | `Ctrl+Shift+P` → `CMake: Configure`，或运行任务 `configure` |
| 构建 | `Ctrl+Shift+B`（默认构建任务 `build`） |
| 构建 + 调试 | `F5`（执行 `preLaunchTask: build`） |
| 烧录 | `Ctrl+Shift+P` → `Tasks: Run Task` → `flash` |
| 清理 | 运行任务 `clean` |

## 文件说明

| 文件 | 作用 |
|---|---|
| `settings.json` | 工具链路径、头文件搜索路径、宏定义（`USE_HAL_DRIVER`、`STM32F103xB`） |
| `launch.json` | Cortex-Debug 调试配置（pyOCD + ST-Link） |
| `tasks.json` | configure / build / flash / clean 四个任务 |

## 工具链路径

本机安装位置（如不同请修改 `settings.json`）：

```
D:/tools/armgcc/bin          arm-none-eabi-gcc、gdb
D:/tools/cmake/bin           cmake
D:/tools/pyenv/Scripts       pyocd（Python 环境内）
```

## 烧录注意事项

1. **ST-Link 不供电**，板子必须用 Type-C 独立供电。
2. 接线只需三根：`SWDIO→TMS`、`SWCLK→TCK`、`GND`。
3. 烧录前把 **BOOT0 跳到 3V3** 并复位；烧录后跳回 **GND** 并复位。
4. 烧录后 USB CDC 需要**物理拔插一次**才会重新枚举。

## SVD 文件

`launch.json` 中引用了 `STM32F103xx.svd`（用于查看外设寄存器）。
若本地没有该文件，可从 STM32CubeMX 安装目录或 CMSIS-SVD 仓库获取；
也可以直接删除 `svdFile` 这一行，不影响调试。

## 命令行等价操作

```bash
cmake --preset Debug
cmake --build --preset Debug
pyocd flash -t stm32f103c8 build/Debug/arm1.elf
```
