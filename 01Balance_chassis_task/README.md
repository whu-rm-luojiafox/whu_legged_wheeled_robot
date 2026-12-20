# 01 · 早期独立底盘工程

[仓库首页](../README.md) · [当前底盘指南](../04balance_firmware_review/src/chassis/README.md) · [同期云台](../02Balance_gimbal_task/README.md)

本目录保留独立 MDK 工程及当时的 STM32CubeMX 生成文件，用于对照旧任务、板级配置和迁移前的目录结构。当前双板工程使用 [04 目录](../04balance_firmware_review/README.md) 内的源码与构建清单。

## 工程记录

| 项目 | 记录值 |
| --- | --- |
| MCU | STM32F407IGH6 |
| [chassis_task.ioc](chassis_task.ioc) | CubeMX 6.12.1，STM32Cube FW_F4 V1.28.1，MDK-ARM V5.32 |
| [chassis_task.uvprojx](MDK-ARM/chassis_task.uvprojx) | 目标 `chassis_task`，ARMCC 5.06 update 5，build 528 |

## 快速阅读

1. 从 [Src/freertos.c](Src/freertos.c) 查看任务注册，再读 [application/chassis_task.c](application/chassis_task.c)。
2. 在 [module/](module/) 查找业务逻辑，在 [service/](service/) 和 [bsp/](bsp/) 查找设备服务与板级接口。[Drivers/](Drivers/) 和 [Middlewares/](Middlewares/) 保存厂商依赖。
3. 对照新版 [chassis_step.c](../04balance_firmware_review/src/chassis/application/runtime/chassis_step.c) 与[单周期说明](../04balance_firmware_review/docs/architecture.md)，可区分哪些职责已经从任务中移出。

若要使用 CMake、车型配置和主机回放，请从[当前底盘的快速开始](../04balance_firmware_review/src/chassis/README.md#快速开始)进入。本目录的 ARMCC 版本记录仅用于复查旧工程。
