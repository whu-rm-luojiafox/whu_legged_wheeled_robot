# 双板固件工程结构

源码版本 `ffa7e2e`，迁移前基线 `522dbc5`。本轮调整底盘目录、目标读取和状态机组织。双板分别构建，共用 `src/common/`，CubeMX 生成代码保留在 `platform/`。

[交互式目录与 67 个源码链接](architecture.html) · [控制数据流](chassis-control.md) · [验证记录](chassis-startup.md#验证) · [历史命名对照](function-renames.md)

![双板固件目录与底盘执行主线](architecture.png)

## 从哪里开始读

先看 [chassis_task.c](../src/chassis/application/runtime/chassis_task.c) 中的周期，再到 [chassis_step.c](../src/chassis/application/runtime/chassis_step.c) 查看谁在什么时候写入目标。需要改变单个行为时，从下表进入对应目录。表内路径相对 `src/chassis/`。

| 入口 | 职责与边界 |
| --- | --- |
| [application/runtime](../src/chassis/application/runtime/) | RTOS 调度、每拍编排和诊断。负责绑定 IMU 数组并把本轮里程传给控制器 |
| [application/sensors](../src/chassis/application/sensors/) | IMU 采集与解算。数组下标见 [ins_axes.h](../src/chassis/protocols/ins_axes.h) |
| [application/communication](../src/chassis/application/communication/) | 串口、遥控输入、CAN 任务和外部数据解析 |
| [application/display](../src/chassis/application/display/) | 显示与遥测 |
| [application/power](../src/chassis/application/power/) | 电池电压与超级电容数据。保留 FreeRTOS 入口 `motor_cmd_task` |
| [config](../src/chassis/config/) | 跨模块默认值、参数类型与在线采样。专用常量随功能维护 |
| [module/state](../src/chassis/module/state/) | 指令快照、姿态、模式、电机数据和行为输入 |
| [module/estimation](../src/chassis/module/estimation/) | 读取电机与 IMU、估计姿态与里程、判定接地 |
| [module/motion](../src/chassis/module/motion/) | 普通移动、停车和航向跟随 |
| [module/behavior](../src/chassis/module/behavior/) | 模式迁移、跳跃、退离、攀爬、起立与恢复 |
| [module/control](../src/chassis/module/control/) | 检查并提交目标、计算反馈、映射输出 |
| [service](../src/chassis/service/) | 电机发送、CAN 与滤波服务 |
| [components](../src/chassis/components/) | 运动学、控制数值算法、设备和界面 |
| [protocols](../src/chassis/protocols/) 与 [bsp](../src/chassis/bsp/) | 数据接口与板级适配 |

## 一拍数据的读写关系

```mermaid
flowchart TD
    T["chassis_task · 采集与调度"] --> O["observer · 姿态、里程、接地"]
    O --> S["chassis_step · 模式与目标规划"]
    P["tuning · 本拍参数"] --> S
    S --> M["普通运动 / 退离 → 跳跃 → 攀爬 → 起立"]
    M --> R["reference_commit · 链路检查与最终目标"]
    R --> C["control_calculate · PID 与 LQR"]
    O -->|只读观测| C
    R -.-> D["兼容镜像 · UI 与调试"]
    C --> A["recovery_apply · 恢复交接"]
    A --> V["control_map · 输出映射与限幅"]
    V --> B["motor_cmd · 分组发送"]
```

行为层通过 `chassis_behavior_input_t` 读取观测，向 `chassis_reference_t` 写目标。`speed_owner` 和 `length_owner` 分别记录速度、腿长的最后写入者。控制器直接读取提交后的目标与里程。姿态里的旧目标镜像由 `chassis_reference_commit` 集中发布。俯仰偏置和俯仰角速度参考仍保留在姿态结构中。

## 本轮变化

| 可检查项 | 迁移前 | 当前 |
| --- | ---: | ---: |
| `application/` 根部直接存放的文件 | 36 | 4 |
| `module/` 根部直接存放的文件 | 32 | 0 |
| `module/` 对底盘应用层头文件的直接引用 | 14 | 0 |
| [攀爬入口](../src/chassis/module/behavior/chassis_climb.c#L289) | 254 行 | 70 行 |
| [退离入口](../src/chassis/module/behavior/chassis_collision.c#L128) | 124 行 | 22 行 |
| [输出映射](../src/chassis/module/control/chassis_control.c#L351) | 106 行 | 64 行 |
| [恢复入口](../src/chassis/module/behavior/chassis_recovery.c#L351) | 88 行 | 24 行 |

共迁移 64 个文件，另增加两份专用配置和 IMU 轴定义。`application/` 下另有五组任务，`module/` 下有五组模块。核心 17 个 C 文件的函数数目从 125 变为 128，六行以内的函数从 29 个降至 25 个，最长 77 行。计数从定义名到闭合花括号，含空行和注释，头文件内联函数未计入。图中 `src/` 的 237 个文件包含库与元数据。

- 攀爬入口保留阶段分派。在同文件内将接近、攀升与退出分别放在 `update_approach`、`update_ascent` 和 `update_exit`。普通左右腿目标在行为覆盖前取样。
- 退离先估计扰动，再推进阶段。制动完成的当拍仍能给出退离目标。
- 恢复逻辑把阶段推进与公共目标写入分开。输出映射先记住上一拍力矩，再统一处理四个关节。左右映射方向与电机发送次序保持原有约定。

## 添加或移动文件

1. 公共默认值放在 `config/`。单一功能的实现、接口和专用 `*_config.h` 保持同级。无需为每个函数增加文件。
2. 同步检查 [ChassisSources.cmake](../cmake/ChassisSources.cmake) 的源文件列表、头文件搜索路径和末尾按路径设置的调试选项。云台和板级代码分别由 [GimbalSources.cmake](../cmake/GimbalSources.cmake) 与 [CubeMxSources.cmake](../cmake/CubeMxSources.cmake) 维护。
3. 更新 [主机回归](../tests/run.py)、交互目录和文档链接。在工程目录执行 `python tests/run.py --firmware`。主机检查包括底盘应用头文件依赖、八个独立模块的编译和行为回放。
4. 大范围迁移后核对调试器所用的 ELF。变量在 RAM 中的绝对地址可能改变。旧监视字段迁移见[字段对照](function-renames.md#底盘字段迁移)。

## 迁移前历史评审

以下为 `3abe4b2` 的等权主观评分，供回看当时的改造依据。代码细读范围为底盘核心，目录统计覆盖双板。当前结果以上方实测变化为准。

| 维度 | 得分 | 主要依据 |
| --- | ---: | --- |
| 数据结构 | 80 | 行为输入只读，速度和腿长目标能追踪来源。聚合结构仍混合观测、目标、PID 和设备指针 |
| 目录结构 | 60 | 两板、公共层和生成代码边界清楚。底盘 68 个文件平铺在两处，专用配置和实现分离，目录之间存在双向引用 |
| 函数结构 | 76 | 调度与控制入口简洁。部分状态机和输出函数职责集中，局部又有大量细小辅助函数 |
| 书写格式 | 88 | 核心样本 46/46 符合排版配置。全工程抽查一致性较低，历史字段的拼写和单位仍需逐步统一 |
| **等权平均** | **76** | **首要问题是同一功能的代码难以一起找到** |
