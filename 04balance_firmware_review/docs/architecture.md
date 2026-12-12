# 双板固件结构评审

评审基线为 `3abe4b2`，日期为 2026-12-12。目录覆盖整个工程，代码细读集中在底盘运动控制。评分衡量新成员能否找到代码、追踪数据并判断修改影响。四项等权，属于工程判断，不代表实车性能或比赛排名。

[打开交互总览，展开 46 个核心文件的建议归属](architecture.html#groups) · [单周期数据流](chassis-control.md) · [回归测试](chassis-startup.md#验证)

![双板固件目录与底盘执行主线](architecture.png)

## 评审结果

| 维度 | 得分 | 主要依据 |
| --- | ---: | --- |
| 数据结构 | 80 | 行为输入只读，速度和腿长目标能追踪来源。聚合结构仍混合观测、目标、PID 和设备指针 |
| 目录结构 | 60 | 两板、公共层和生成代码边界清楚。底盘 68 个文件平铺在两处，专用配置和实现分离，目录之间存在双向引用 |
| 函数结构 | 76 | 调度与控制入口简洁。部分状态机和输出函数职责集中，局部又有大量细小辅助函数 |
| 书写格式 | 88 | 核心样本 46/46 符合排版配置。全工程抽查一致性较低，历史字段的拼写和单位仍需逐步统一 |
| **等权平均** | **76** | **首要问题是同一功能的代码难以一起找到** |

## 为什么看起来碎

以攀爬为例。读 [chassis_climb.c](../src/chassis/module/chassis_climb.c) 和 [chassis_climb.h](../src/chassis/module/chassis_climb.h) 时，需要去 `application/` 找 [chassis_climb_config.h](../src/chassis/application/chassis_climb_config.h)。跟随、停车、退离和起立也有相同情况。`application/` 同时容纳 RTOS 任务、通信、参数、诊断和输出，目录名对定位文件的帮助有限。

- **集中度**　底盘 110 个文件中，`application/` 直接放了 36 个，`module/` 直接放了 32 个，合计约 62%。后者包含 13 对 C 源文件与头文件，另有 6 个独立头文件。删除头文件对改善定位帮助有限。
- **依赖方向**　`module/` 有 12 个文件直接引用 `application/` 的头文件，合计 14 处，其中 12 处是配置。另两处是 [观测模块](../src/chassis/module/chassis_observer.c) 引入 `ins_task.h` 和 [单周期入口](../src/chassis/module/chassis_step.c) 引入 `chassis_tuning.h`。反向也有任务引用模块。这里统计的是目录之间的直接引用，不能据此断言存在循环包含。
- **接口边界**　[行为输入](../src/chassis/module/chassis_behavior.h) 与 [目标结构](../src/chassis/module/chassis_reference.h) 已分开。`module/` 中仍有 5 个 C 文件使用 `chassis_move_t`，分别是模式、观测、恢复、控制和调度。[chassis_task.h](../src/chassis/application/chassis_task.h) 也会把完整类型传给只需任务入口的调用方。
- **字段归属**　[chassis_posture_info_t](../src/chassis/module/chassis_state.h) 同时保存测量值和 `*_set`。追踪目标时先读 `chassis_reference_t` 的 `speed_owner` 和 `length_owner`，再看 [最终提交](../src/chassis/module/chassis_reference.c)。后续可以把旧调试字段的同步集中保留在提交处，先让新增算法直接消费只读目标。

## 建议目录

下面是分组预览，当前工程未搬迁。保留现有 `application/` 与 `module/` 两个入口，按功能在下一层归类。每个功能的专用配置随实现存放，跨功能默认值与在线参数放入 `config/`。括号内只统计本次归类的 46 个文件。

```text
src/chassis/
├─ application/
│  └─ runtime/       (6)  task · step · diagnostics
├─ config/           (4)  config · parameters · tuning
├─ module/
│  ├─ state/         (7)  types · state · actuators · fwd · behavior · command
│  ├─ estimation/    (4)  observer · contact
│  ├─ motion/        (8)  motion · position · follow 及专用配置
│  ├─ behavior/     (11)  mode · climb · collision · recovery 及专用配置
│  └─ control/       (4)  reference · control
├─ service/          (2)  motor_cmd 与现有通信服务并列
├─ components/            数值算法、设备和界面
├─ protocols/             设备协议
└─ bsp/                   板级接口
```

`application/` 余下 22 个文件属于其他板上任务及支持代码。可按通信、传感器、显示与电源逐组归档。仅在一组文件有共同维护场景时建目录，C 文件和配套头文件保持同级。云台的 `module/` 仅有 3 个文件，可以保留现有层次。

**对照一次真实查找**　修改停车逻辑时，在 `module/motion/` 同时打开 `chassis_position.c`、`chassis_position.h` 和 `chassis_position_config.h`。追上游输入看同目录的 `chassis_motion.c`。需要确认谁最终覆盖停车目标时，再去 `application/runtime/chassis_step.c` 读调用顺序。

## 函数与书写

[任务入口](../src/chassis/application/chassis_task.c) 和 [单周期入口](../src/chassis/module/chassis_step.c) 各有两个函数，按执行顺序阅读即可。核心样本共 125 个 C 函数，长度中位数 12 行，29 个不超过 6 行。短函数应当能表达一个条件、换算或状态迁移。只转发同一串参数的包装可以合并。

| 入口 | 行数 | 阅读障碍与改进建议 |
| --- | ---: | --- |
| [chassis_climb_update](../src/chassis/module/chassis_climb.c#L181) | 254 | 包含 10 个阶段分支。保留一处可见的状态转换，优先整理阶段进入条件与共用退出处理 |
| [chassis_collision_update](../src/chassis/module/chassis_collision.c#L17) | 124 | 扰动估计与退离状态推进混在一起，可在同一文件内分开数值计算和状态更新 |
| [chassis_control_map](../src/chassis/module/chassis_control.c#L335) | 106 | 模式选择、映射和输出缓存同处一段，先标明每段的输入与唯一写入点 |
| [chassis_recovery_update](../src/chassis/module/chassis_recovery.c#L286) | 88 | 所在文件已有 28 个函数。按阶段排列辅助函数，再评估是否需要拆分 |

四个函数以外的入口均不超过 80 行。优先按职责和调用顺序整理，避免机械地按行数建文件。已有 `yaw_angle_sett`、`forque_L` 等历史名称和新字段 `yaw_rad`、`speed_m_s` 风格不同。若需要改名，先查调试表达式和导出脚本，保留迁移对照。

## 统计与迁移检查

- 目录数字统计 `src/` 下版本管理中的全部 234 个文件，含库与元数据。两块板各选一份源码清单，实际构建以 [Firmware.cmake](../cmake/Firmware.cmake) 为准。
- 核心样本为 `src/chassis/module/` 的全部 32 个文件，以及 `application/` 的 `chassis_*` 和 `motor_cmd.*` 共 14 个文件。函数统计仅覆盖其中 17 个 `.c`，从定义名所在行计至闭合花括号，含空行和注释，排除头文件内联函数。行数用于定位阅读负担。
- 按 [.clang-format](../.clang-format) 执行 `clang-format --dry-run --Werror --style=file`。扩展样本通过 165/211，覆盖三棵源码目录的 C 源文件与头文件，排除 `Include/`、`chassis_mpc/`、OLED 资源、字库及专项业务文件。格式结果只衡量排版，命名与注释另作人工评估。
- 若实施迁移，先把五份专用配置与各自实现放在一起，再调整公共配置和调度入口。同步更新 [ChassisSources.cmake](../cmake/ChassisSources.cmake) 的源文件、搜索路径及按路径设置的编译选项，检查 [主机测试](../tests/run.py) 和文档中的旧路径。每批运行 `python tests/run.py --firmware`，核对调试符号与主机回放。函数改动单独提交，便于区分路径和行为变化。
