# 02 · 早期独立云台工程

[仓库首页](../README.md) · [当前云台指南](../04balance_firmware_review/src/gimbal/README.md) · [同期底盘](../01Balance_chassis_task/README.md)

本目录保留独立 MDK 工程及当时的 STM32CubeMX 生成文件。查阅历史项目时注意 `standard_robot` 是该云台工程的旧目标名。当前双板工程中的对应目录是 [src/gimbal/](../04balance_firmware_review/src/gimbal/)。

## 工程记录

| 项目 | 记录值 |
| --- | --- |
| MCU | STM32F407IGH6 |
| [standard_robot.ioc](standard_robot.ioc) | CubeMX 5.2.1，STM32Cube FW_F4 V1.24.1，MDK-ARM V5 |
| [standard_robot.uvprojx](MDK-ARM/standard_robot.uvprojx) | 目标 `standard_robot`，ARMCC 5.06 update 5，build 528 |

## 快速阅读

| 旧目录 | 职责 | 新工程对应入口 |
| --- | --- | --- |
| [Src/](Src/) 与 [Inc/](Inc/) | 初始化、任务注册与板级声明 | [云台板级文件](../04balance_firmware_review/platform/stm32f407/gimbal/cubemx/) |
| [application/](application/) | 任务与应用代码 | [任务目录](../04balance_firmware_review/src/gimbal/application/) |
| [components/](components/) 与 [my_UI/](my_UI/) | 通用组件与历史 UI 资料 | [显示组件](../04balance_firmware_review/src/gimbal/components/ui/) |
| [bsp/](bsp/) | 板级接口 | [云台 BSP](../04balance_firmware_review/src/gimbal/bsp/) 和 [公共 BSP](../04balance_firmware_review/src/common/bsp/) |

若要在电脑上检查公共头文件、UI 内存布局和提示音，按[当前云台的快速开始](../04balance_firmware_review/src/gimbal/README.md#快速开始)操作。该测试验证 `04` 目录中的组件，不覆盖这里保留的旧源码。
