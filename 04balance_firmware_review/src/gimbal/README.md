# 云台板 · Gimbal

[仓库首页](../../../README.md) · [双板工程](../../README.md) · [底盘板](../chassis/README.md) · [组件说明](../../docs/gimbal-foundation.md) · [提示音](../../docs/sound.md)

云台板包含传感器采样、输入采集、界面显示、板间通信和周期任务。本页从可以在电脑上独立验证的 UI、内存池和提示音开始，再说明这些组件怎样接入工程。

## 快速开始

使用 Python 3 和主机 GCC 或 Clang。以下命令在 `04balance_firmware_review/` 执行。若当前位于 `src/gimbal/`，先运行 `Set-Location ../..`。

```powershell
python tests/run.py --foundation-only
```

运行成功会依次出现四组 `PASS`。测试会在临时目录内编译、运行程序，无需开发板。若找不到 GCC，参见[主机编译器选择](../../README.md#主机测试)。

| 输出关键词 | 验证内容 | 测试入口 |
| --- | --- | --- |
| `standalone headers` | 头文件可重复包含，基础实现可离开 HAL 编译 | [run.py](../../tests/run.py) |
| `UI headers` | 结构大小、字段偏移和调用方对齐方式 | [headers.c](../../tests/host/foundation/headers.c) |
| `isolated pools` | 多池隔离、碎片合并、分配失败和一万次操作 | [memory.c](../../tests/host/foundation/memory.c) |
| `sound boot` | 开机音、队列、故障恢复、计时回绕和模拟 PWM | [sound.c](../../tests/host/sound.c) |

## 配置要求

| 项目 | 当前工程 |
| --- | --- |
| 板型 | STM32F407IGH6，FreeRTOS，系统节拍 1 kHz |
| 工程记录 | [standard_robot.ioc](../../platform/stm32f407/gimbal/cubemx/standard_robot.ioc) 使用 CubeMX 6.15.0 和 STM32Cube FW_F4 V1.28.3 |
| 工具链 | CMake ≥ 3.21、Ninja、Arm Compiler 6。预设名为 `gimbal`，输出目录为 `build/gimbal/` |
| 任务与源码 | [任务注册](../../platform/stm32f407/gimbal/cubemx/Src/freertos.c) · [源码清单](../../cmake/GimbalSources.cmake) |
| 公共依赖 | [公共头文件](../common/include/) · [板间数据定义](../common/protocols/) · [第三方库](../../third_party/) |

系统节拍决定调度计时的粒度。各任务的实际间隔还受等待、抢占和运行时间影响，不能由节拍频率推算出实际采样率。

## 目录与职责

```text
src/gimbal/
├── application/       任务入口与调度
│   ├── sensors/       IMU 采样与姿态数据
│   ├── display/       显示与裁判系统数据
│   └── communication/ 板间串口、运动输入记录与数据交接
├── module/            指令处理、运动快照与失效保护
├── components/        UI、内存池、算法与控制器
├── service/           CAN 数据路由
├── drivers/           IMU 与遥控设备驱动
├── board/             板级映射
├── bsp/               MCU 外设操作
└── config/            板级参数
```

[任务入口](application/gimbal_task.c)是周期处理的阅读起点。[运动通信模块](module/gimbal_motion_cycle.c)记录快照序号和时效，[通信任务](application/communication/uart_task.c)负责板间收发。对应提交的快照范围和保护条件见[云台基础组件](../../docs/gimbal-foundation.md)。

## 修改一个组件时从哪里读

- **界面类型**　先看 [rm_ui_types.h](components/ui/rm_ui_types.h) 的图形与文本定义，再看 [rm_client_ui.h](components/ui/rm_client_ui.h) 的公共接口。[rm_ui_wire.h](components/ui/rm_ui_wire.h) 负责内部封装。修改结构体后关注调用者原有的内存对齐是否恢复。
- **内存分配**　[heap_pool.h](components/support/heap_pool.h) 定义调用方持有的存储和统计量。[heap_allocator.c](components/support/heap_allocator.c) 提供默认池与临界区。总空闲字节数大于申请量时，碎片仍可能让一次分配失败。
- **提示音**　[sound_score.c](../common/application/sound/sound_score.c) 描述音型，[sound_player.c](../common/application/sound/sound_player.c) 管理队列与播放进度。可以先对照[声音说明](../../docs/sound.md)和[试听文件](../../docs/sound-preview.wav)。

## 读测试结果时注意

基础测试不覆盖真实串口、电机、传感器或 FreeRTOS 抢占。主机模拟的临界区只能检查进入和退出状态。板间通信还要区分本端提交、DMA 完成和对端接收，这三个事件的计数含义不同。
