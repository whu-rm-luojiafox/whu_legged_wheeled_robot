# 珞珈狐 · 串联轮腿平衡机器人

武汉大学 RoboMaster 珞珈狐团队的串联轮腿开发仓库。双板工程运行在两块 STM32F407IGH6 上。底盘板负责状态估计、平衡和行走，云台板负责输入采集、姿态数据和界面等任务。两板共用协议定义和部分基础组件，各自编译。

**[双板工程](04balance_firmware_review/README.md) · [底盘指南](04balance_firmware_review/src/chassis/README.md) · [云台指南](04balance_firmware_review/src/gimbal/README.md) · [开发规范](04balance_firmware_review/docs/development.md)**

## 先选入口

| 想做什么 | 从这里开始 |
| --- | --- |
| 第一次打开仓库，检查电脑环境 | [快速开始](#快速开始) |
| 看底盘一次控制周期如何运行 | [底盘周期与配置](04balance_firmware_review/src/chassis/README.md) |
| 看云台板的任务、组件和离线测试 | [云台板架构](04balance_firmware_review/src/gimbal/README.md) |
| 查询公共驱动、总线与数据结构 | [设备接口](04balance_firmware_review/docs/drivers.md) · [公共层](04balance_firmware_review/src/common/) |
| 对照早期独立 Keil 工程 | [01 底盘](01Balance_chassis_task/README.md) · [02 云台](02Balance_gimbal_task/README.md) |

## 快速开始

本指南对应 `fan-branch`。在 GitHub 上请先确认左上角的分支选择器，避免将其他分支的工程目录当作本页版本。

下面以 Windows PowerShell 为例，从仓库根目录执行。首次检查需要 Python 3 和能在本机运行 C11 程序的 GCC 或 Clang。无需连接开发板，也不用先安装 Keil。

```powershell
Set-Location .\04balance_firmware_review
python --version
python tests/run.py --foundation-only
```

看到四组 `PASS` 表示独立头文件、UI 布局、内存池、声音逻辑均通过。若提示找不到主机编译器，见[指定编译器和排错](04balance_firmware_review/README.md#主机测试)。若当前目录没有 `04balance_firmware_review`，先确认检出的分支和工作目录。

## 工程结构

```mermaid
flowchart LR
    Chassis["底盘板 · chassis"] <-->|"板间 UART"| Gimbal["云台板 · gimbal"]
    Common["公共协议、驱动与组件"] --> Chassis
    Common --> Gimbal
    Tests["主机回归"] -.-> Common
    Tests -.-> Chassis
    Tests -.-> Gimbal
```

| 目录 | 用途 |
| --- | --- |
| [04balance_firmware_review/](04balance_firmware_review/) | 当前双板 CMake 工程，包含源码、板级文件、测试和文档 |
| [01Balance_chassis_task/](01Balance_chassis_task/) · [02Balance_gimbal_task/](02Balance_gimbal_task/) | 两套早期独立工程，保留各自的 CubeMX 和 MDK 配置 |
| [LQR拟合/](LQR拟合/) | 模型与拟合资料，基础测试不依赖此目录 |
| [docs/](docs/) | 仓库级协作和坐标系资料。固件设计文档在 [04 工程的 docs/](04balance_firmware_review/docs/) |

当前工程的构建清单从 `04balance_firmware_review/` 内部取源文件。改动 `01` 或 `02` 下的同名文件不会改变 `04` 的构建结果。复查历史问题时，请同时记录分支、提交号和板型。
