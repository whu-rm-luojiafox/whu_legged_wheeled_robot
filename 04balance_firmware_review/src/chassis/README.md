# 底盘板 · Chassis

[仓库首页](../../../README.md) · [双板工程](../../README.md) · [云台板](../gimbal/README.md) · [控制说明](../../docs/chassis-control.md) · [启动与诊断](../../docs/chassis-startup.md)

底盘任务采集板间指令、IMU 和电机反馈，估计车体状态并更新运动目标。板上任务与主机回放共用 `chassis_step()`，可从同一入口追踪一次计算。

## 快速开始

在 `04balance_firmware_review/` 执行。若终端当前位于 `src/chassis/`，先运行 `Set-Location ../..`。首次构建使用已提交的 CubeMX 文件。

```powershell
cmake --preset chassis -DCHASSIS_PROFILE=balance_04
cmake --build --preset chassis
Get-ChildItem build/chassis/chassis_firmware.*
```

配置输出应包含 `Chassis profile: balance_04`。成功后会看到 `.elf`、`.map`、`.hex` 和 `.bin`。查看调试符号用 ELF，核对内存分布用 MAP。

## 配置要求

| 配置项 | 仓库约定 |
| --- | --- |
| 主控与 RTOS | STM32F407IGH6，FreeRTOS。任务注册见 [freertos.c](../../platform/stm32f407/chassis/cubemx/Src/freertos.c) |
| 构建环境 | Windows、CMake ≥ 3.21、Ninja、Arm Compiler 6。详见[公共配置要求](../../README.md#配置要求) |
| 板级工程 | [chassis_task.ioc](../../platform/stm32f407/chassis/cubemx/chassis_task.ioc) 记录 CubeMX 6.15.0 和 FW_F4 V1.28.1 |
| 车型 | 默认 [balance_04.h](config/profiles/balance_04.h)，`CHASSIS_PROFILE` 填不含扩展名的文件名 |
| 参数 | [板级默认值](config/chassis_config.h) · [参数类型](config/chassis_parameters.h) · [每拍采样](config/chassis_tuning.c) |
| 设备与构建清单 | [CAN 映射](board/chassis_can_map.h) · [手写源码](../../cmake/ChassisSources.cmake) |

如果 Ninja 已在 `PATH` 中，但安装位置与默认预设不同，可单独指定本机路径。替换下例的 Arm Compiler 目录后执行。自定义构建目录要在两条命令中保持一致。

```powershell
$ninjaExe = (Get-Command ninja -CommandType Application).Source
cmake --preset chassis -B build/chassis-local "-DCMAKE_MAKE_PROGRAM=$ninjaExe" "-DARMCLANG_ROOT=D:/Keil5/ARM/ARMCLANG"
cmake --build build/chassis-local
```

出现 `Unknown chassis profile` 时核对 [profiles/](config/profiles/) 中的文件名。切换配置只决定编译进工程的车型头文件，不会重新生成机构模型或 LQR 系数。

## 从一次周期读懂代码

```mermaid
flowchart TD
    A["chassis_task · 任务调度"] --> B["采集指令、IMU 和电机快照"]
    B --> C["estimation · 更新观测"]
    C --> D["chassis_step · 读取参数、更新模式"]
    D --> E["motion / behavior · 生成目标并处理行为覆盖"]
    E --> F["chassis_reference_commit · 提交本拍目标"]
    F --> G["control · 计算和映射输出"]
    G --> H["service · 分组发送并记录诊断"]
```

| 想追踪的问题 | 阅读顺序 |
| --- | --- |
| 本拍采到了什么 | [任务入口](application/runtime/chassis_task.c) → [板间指令](module/state/chassis_command.c) → [观测器](module/estimation/chassis_observer.c) |
| 哪个模块最终决定目标 | [单周期入口](application/runtime/chassis_step.c) → [运动规划](module/motion/) 与 [行为](module/behavior/) → [目标提交](module/state/chassis_reference.c) |
| 输出如何交给硬件 | [控制计算](module/control/) → [设备服务](service/) → [底层驱动](drivers/) |
| 哪些状态会跨周期保留 | [状态定义](module/state/) · [状态与复位边界](../../docs/development.md#复位边界) |

## 离线检查与日志

[周期回放](../../tests/host/control.c)覆盖输入失效、重新初始化和阶段交接。[行为测试](../../tests/host/behavior.c)与[控制器测试](../../tests/host/controller.c)分别验证两侧的独立性。主机环境见[测试指南](../../README.md#主机测试)。

已有 `chassis_startup_trace` 的完整二进制快照（38,920 字节）时，可使用 Python 标准库导出 CSV。`startup.bin` 指记录缓冲区的转储，固件文件 `chassis_firmware.bin` 不能用于这个命令。

```powershell
python tools/chassis/startup_csv.py --help
python tools/chassis/startup_csv.py startup.bin startup.csv
```

读日志时先看 `chassis_move.motion_link`。`0` 表示近期无可接受的板间帧，`1` 表示运动请求可用，`2` 表示板间有通信但运动请求被抑制。`arm_blockers` 只在检查使能条件时更新，不能代替周期链路记录。更多字段见[调试数据](../../docs/chassis-startup.md#调试数据)。
