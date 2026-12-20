# 珞珈狐轮腿机器人 · 双板固件

[仓库首页](../README.md) · **[底盘板](src/chassis/README.md)** · **[云台板](src/gimbal/README.md)** · [架构说明](docs/architecture.md) · [开发规范](docs/development.md)

本目录是 CMake 工程根目录。底盘和云台各有一套应用、外设配置和输出目录，共用 FreeRTOS、CMSIS、板间数据类型与部分驱动。本文命令均在本目录的 PowerShell 中执行。

## 快速开始

| 你的目标 | 推荐入口 | 成功标志 |
| --- | --- | --- |
| 首次检查电脑环境 | [主机测试](#主机测试) | 四组基础测试输出 `PASS` |
| 查看底盘配置、构建与周期回放 | [底盘开发指南](src/chassis/README.md) | 识别 `balance_04`，生成底盘产物 |
| 了解云台任务、公共组件和测试范围 | [云台开发指南](src/gimbal/README.md) | 能从接口定位到实现与对应测试 |
| 查看已有模块与历史改名 | [源码结构](docs/architecture.md) · [函数改名对照](docs/function-renames.md) | 可按模块定位文件和职责 |

## 主机测试

安装 Python 3 和支持 C11 的本机 GCC 或 Clang。基础测试只依赖 Python 标准库和主机 C 工具链。仓库中的 Python 依赖清单另用于离线模型工具。

```powershell
python --version
python tests/run.py --foundation-only
```

脚本按优先级读取 `--cc`、环境变量 `CC`、`build/host-cc.txt`，最后查找 `PATH` 中的 `gcc`。编译器必须生成能在当前电脑运行的程序。下面的示例适用于编译器未加入 `PATH` 的情况，请替换成本机路径。

```powershell
python tests/run.py --foundation-only --cc "C:\mingw64\bin\gcc.exe"
```

基础测试依次检查头文件独立性、UI 结构体布局、内存池和声音逻辑。详细覆盖范围见[测试入口](tests/run.py)与[组件测试说明](docs/gimbal-foundation.md#独立验证)。结果不涵盖实际任务抢占、中断延迟和外设时序。

## 配置要求

| 项目 | 底盘 | 云台 |
| --- | --- | --- |
| 主控与系统 | STM32F407IGH6 · FreeRTOS | STM32F407IGH6 · FreeRTOS |
| CMake 预设 | `chassis` | `gimbal` |
| 手写源码清单 | [ChassisSources.cmake](cmake/ChassisSources.cmake) | [GimbalSources.cmake](cmake/GimbalSources.cmake) |
| 板级配置 | [chassis_task.ioc](platform/stm32f407/chassis/cubemx/chassis_task.ioc) | [standard_robot.ioc](platform/stm32f407/gimbal/cubemx/standard_robot.ioc) |
| CubeMX 项目记录 | 6.15.0 · FW_F4 V1.28.1 | 6.15.0 · FW_F4 V1.28.3 |
| 默认输出目录 | `build/chassis/` | `build/gimbal/` |

- **构建工具**　[CMakeLists.txt](CMakeLists.txt) 要求 CMake ≥ 3.21。仓库使用 Ninja、Arm Compiler 6 和预编译 ARM 库，已有构建记录使用 ARMClang 6.7。[工具链文件](cmake/toolchains/armclang.cmake) 会查找 `armclang`、`armar`、`armlink`、`armasm` 和 `fromelf`。
- **本机路径**　[预设](CMakePresets.json) 中的 `ARMCLANG_ROOT` 指向含 `bin/` 的目录，`CMAKE_MAKE_PROGRAM` 指向 Ninja 可执行文件。两项都带有 Windows 本机路径，换电脑时可用 CMake 缓存参数覆盖，或保存在已忽略的 `CMakeUserPresets.json`。
- **生成文件**　仓库已包含板级源文件和 MDK 清单。只有调整外设或重新生成工程时才需要 CubeMX。两板的固件包版本以各自 `.ioc` 为准。

```powershell
cmake --version
cmake --list-presets
ninja --version
```

`cmake --list-presets` 应列出两块板。它只读取配置，不能证明编译器、授权和链接库都可用。

## 工程结构

```text
04balance_firmware_review/
├── src/
│   ├── chassis/          底盘任务、状态估计与控制
│   ├── gimbal/           云台任务、传感器与显示组件
│   └── common/           公共协议、驱动、校准与声音
├── platform/stm32f407/   两套 CubeMX 工程、启动文件、链接布局
├── cmake/                板型清单、工具链、公共构建规则
├── third_party/          FreeRTOS、CMSIS 等依赖
├── tests/host/           主机测试及模拟接口
├── tools/chassis/        启动记录导出与离线模型工具
└── docs/                 架构、开发规范、诊断和历史记录
```

手写模块在 `src/` 下维护。增删源文件时同步对应的板级清单和测试。[CubeMxSources.cmake](cmake/CubeMxSources.cmake) 从各板的 `.uvprojx` 读取生成源码路径。板级初始化中需要保留的手写内容放在 `USER CODE` 区域。

两板按同一份[帧定义](src/common/protocols/robot_link_frames.h)解释 52 字节命令帧和 8 字节回传帧。[布局检查](platform/stm32f407/robot_link_layout_checks.c)负责校验编译后的字段布局。帧长相同的版本也可能有不同的校验规则，比较日志时请记录两板提交号。

## 维护索引

| 需要核对的内容 | 对应文件 |
| --- | --- |
| 任务周期与调试记录 | [底盘周期说明](docs/chassis-startup.md) · [云台基础组件](docs/gimbal-foundation.md) |
| 校准数据的保存顺序和空间 | [公共校准任务](src/common/application/calibrate_task.c) · [存储布局](src/common/application/calibration_internal.h) |
| 电量和提示音 | [电池采样](src/chassis/application/power/battery_voltage_task.c) · [双板告警任务](src/common/application/sound/buzzer_alarm_task.c) |
| 显示和输入类型 | [输入设备说明](docs/input-devices.md) · [UI 类型](src/gimbal/components/ui/rm_ui_types.h) |
| 代码格式与命名 | [.clang-format](.clang-format) · [开发规范](docs/development.md) · [函数改名对照](docs/function-renames.md) |

## 常见问题

| 现象 | 优先检查 |
| --- | --- |
| 找不到 `tests/run.py` 或预设 | `Get-Location` 应位于包含 `CMakePresets.json` 的本目录 |
| `Host GCC or Clang required` | 用 `--cc` 指定本机编译器，检查旧的 `build/host-cc.txt` |
| 找不到 Ninja、`armasm` 或 `fromelf` | 检查预设内两个路径及工具链安装内容。更换工具链后使用新的构建目录 |
| 找不到 `Src/main.c` | 核对该板 `cubemx/MDK-ARM/` 的项目清单及相对路径 |
| 云台构建日志出现 `chassis_firmware` | [公共构建脚本](cmake/Firmware.cmake) 沿用历史目标名，实际板型看 `ROBOT_BOARD` 和输出文件前缀 |

[驱动接口](docs/drivers.md) · [公共声音](docs/sound.md) · [交互式源码索引，下载后用浏览器打开](docs/architecture.html) · [历史迁移与构建记录](docs/migration-history.md)
