# 云台基础组件

[源码索引](architecture.html#board-index) · [组件清单](../cmake/GimbalSources.cmake) · [公共声音](sound.md)

本文前半部分的客户端显示类型、通用内存池和两板声音模块保持不变。本轮继续拆分云台周期、输入和控制指令，统一发送帧，给板间帧增加载荷校验，并同步主机测试与文档。控制参数和主要运动计算顺序保持；运动保护改在拍末与整帧一起组合，发送前只做门控。

## 修改入口

| 修改目的 | 文件 | 设计约定 |
| --- | --- | --- |
| 检查界面中的图形、数字、文本类型 | [rm_ui_types.h](../src/gimbal/components/ui/rm_ui_types.h) | 仅依赖标准整数类型，保留旧字段名。 |
| 查看对外界面 API | [rm_client_ui.h](../src/gimbal/components/ui/rm_client_ui.h) | 调用者无须引入 HAL、串口或内部封装定义。 |
| 检查显示内部封装类型 | [rm_ui_wire.h](../src/gimbal/components/ui/rm_ui_wire.h) | 单字节对齐限制在各自结构定义内。 |
| 了解内存的申请、释放与合并 | [heap_pool.c](../src/gimbal/components/support/heap_pool.c) | 调用方持有缓冲区和状态，各池独立，不带板级锁。 |
| 查看默认内存池与临界区 | [heap_allocator.c](../src/gimbal/components/support/heap_allocator.c) | 旧接口保持不变，按需初始化，默认 60 KiB。 |
| 修改开机旋律和音型 | [sound_score.c](../src/common/application/sound/sound_score.c) | 根据音型、板型和经过的毫秒数返回频率，无全局可写状态。 |
| 查看提示音排队和恢复 | [sound_player.c](../src/common/application/sound/sound_player.c) | 每个实例独立保存灯效心跳、队列、当前乐句和起始时间。 |

## 接口和兼容范围

- `rm_client_ui.h` 不再定义 `NULL`、`__FALSE`、`Uint8_t` 和 `U8`。内部地址常量及封装结构移至 `rm_ui_wire.h`。旧绘图函数和 CRC 函数签名保留。两种校验共用 [公共实现](../src/common/components/algorithm/crc8_crc16.c)，不再持有第二套查表数组。
- `heap_pool_init` 只在没有存活对象时初始化。池内使用相对偏移，块头与有效载荷按 8 字节对齐。`heap_pool_alloc` 首次适配，`heap_pool_release` 在地址有序的空闲链上合并相邻块。空闲字节数包含空闲块头，不代表单次最大可分配长度。释放时必须使用本池返回的有效指针，调用方负责同一实例的并发互斥。
- 默认堆适配层继续提供 `heap_malloc`、`heap_free` 和水位查询。容量宏、锁及日志实现细节已从公共头文件中移除。目前工程没有调用该默认堆的业务模块，FreeRTOS 分配器不受影响。
- 声音模块的 `sound_player_init`、`sound_player_step` 签名保持不变。旧的 `player.led_offline` 字段现在位于 `player.led.offline`。状态结构发生变化，跨版本不能直接复用二进制快照。两个板都需要重新编译引用它的源文件。

## 独立验证

在项目根目录执行 `python tests/run.py --foundation-only`。主机编译器按 `--cc`、`CC`、`build/host-cc.txt`、`gcc` 的顺序选择。完整主机测试也包含这一组。

- [头文件测试](../tests/host/foundation/headers.c) 在调用方已有两字节对齐时包含显示头，检查对齐恢复、结构大小和字段偏移。测试脚本还会单独重复包含七个公开或内部头文件。
- [内存池测试](../tests/host/foundation/memory.c) 覆盖双实例、非对齐缓冲区、失败保持、碎片合并、最低空闲量、模拟临界区恢复以及一万次确定性操作。模拟锁只验证进入与退出时的状态。
- [声音测试](../tests/host/sound.c) 覆盖音高、开机、排队、计时回绕、恢复与模拟 PWM。纯内存池和音型模块在不提供板级头文件的情况下单独编译。

本轮另用改动前源码做了一次新旧对照。两种 CRC 分别对照 65,792 组长度和初值组合，双板播放器共对照 500,000 个时间点，结果一致。这些对照使用本次修改前的临时副本，不属于日常测试命令。主机测试无法验证实机时序、硬件音量或整机行为。

## 云台周期、输入与统一发送帧

- [gimbal_task.c](../src/gimbal/application/gimbal_task.c) 只保留 RTOS 调度。[gimbal_runtime.c](../src/gimbal/application/gimbal_runtime.c) 读取遥控、IMU、自瞄和驱动时间，运行射击，调用周期核心，再发送 CAN、发布链路帧和只读状态。遥控输入和运动状态由 [gimbal_remote_snapshot](../src/gimbal/application/communication/gimbal_remote_motion.c) 在同一个临界区内成对取得；本拍运动 `motion_before` 与指令输入来自同一帧，拍末再取 `motion_after` 检查计算期间是否换帧。[gimbal_cycle.c](../src/gimbal/application/gimbal_cycle.c) 不包含 HAL、FreeRTOS、全局控制对象或通信模块，只接收显式状态、输入样本和时间，返回俯仰电流和统一发送帧。
- 周期状态位于 `gimbal_cycle_state_t`：`gimbal_state.h` 只保存俯仰电机、PID 和偏航反馈数值，`gimbal_mode_state_t` 保存初始化计时，`gimbal_operator_state_t` 保存键控使能和自瞄锁存，运动模块保留自己的守护状态。`gimbal_cycle_init_state`、`gimbal_cycle_step`、`gimbal_cycle_finalize` 分别负责初始化、本拍控制和拍末运动组合，复位不再依赖函数内静态量。
- 其他任务读取云台状态时使用 `gimbal_state_snapshot`，窗口只包含累计偏航、俯仰、模式、自瞄使能和发布序号，读取在临界区完成。`get_gimbal_data` 和 `get_chassis_data_point` 已移除；调试状态从 `gimbal_cycle_state` 查看。
- 输入先由 [gimbal_operator.c](../src/gimbal/module/gimbal_operator.c) 从 `remote_input_t` 映射为有名字的轴、键、鼠标和拨杆动作，再交给 [gimbal_command.c](../src/gimbal/module/gimbal_command.c) 和 [shoot.c](../src/gimbal/application/shoot.c)。控制与射击不再直接检查键位常量；能力位或拨杆掩码缺失时不会因为零值产生假动作。`command_enabled` 和 `auto_aim_enabled` 在操作者模块中按边沿锁存。
- [gimbal_cycle_finalize](../src/gimbal/application/gimbal_cycle.c) 把控制帧、当拍运动快照、诊断和序号组合为同一个 `gimbal_tx_frame_t`。[gimbal_link_tx.c](../src/gimbal/application/communication/gimbal_link_tx.c) 只发布这一对象；UART 先复制整帧，再做发送门控，不再读取另一套运动发布或改写已经组合好的字段。帧用独立 `valid` 标志表示是否发布，不把序号零当作空哨兵；`uint32_t` 序号回绕到零时仍是有效帧。有效运动帧还要求发送时最新遥控样本有效、未过期且故障序号与快照一致；已抑制帧只需帧本身新鲜即可发出。
- 板间命令帧和裁判帧在原有对齐空隙中增加 CRC16-CCITT，仍分别为 52 字节和 8 字节。接收器在收齐整帧后校验载荷，失败时不更新输入。该字段占用了旧固件写零的填充位，因此**两板必须同时升级**，旧帧会被校验拒绝。
- 遥控输入仍为 16 个通道、8 个拨杆、能力位、有效性和样本序号。公共头文件不依赖 BSP 或板型。云台用 `GIMBAL_REMOTE_DEVICE` 在 VT03 和 ET08A 解码器之间切换，细节和未验证项见[输入设备说明](input-devices.md)。

## 底盘运动指令的遥控失效保护

云台会独立记录带校验的遥控帧是否到达、底盘运动通道是否有效，以及帧间是否断流超过 100 ms。[运动周期模块](../src/gimbal/module/gimbal_motion_cycle.c) 接收一次指令计算前后的遥控样本序号。序号变化时保留上一份完整运动快照，并对当拍统一发送帧显式写入抑制状态。拍末组合完成后再由 UART 做门控；UART 不修改控制帧中的运动字段。遥控掉线期间，板间链路仍发送抑制帧，底盘保留最近有效的平衡支撑模式和腿高，清除平移、旋转、跳跃、攀爬和自救请求，并暂停自动跟随和新的启动。进行中的行为沿用底盘各自的退出条件。

恢复通信后须检测到摇杆回中、底盘动作键释放，才恢复传递运动指令。底盘冷启动的失能档确认仍按原有使能流程处理。100 ms 门限来自现有底盘板间超时值，尚未用实车测量遥控间隔或停稳时间。

调试器中 `gimbal_motion_tx_blockers` 记录最近一次发送检查的合成位：低 3 位表示未收到样本、遥控超时、样本无效；位 8、16 表示等待回中、运动指令无效；位 32、64、128 表示快照或其输入样本过期、样本换拍、尚无运动发布。位值可叠加。发送门控为零时帧被提交，但合成位仍可能非零，表示该帧已经是抑制帧。

`gimbal_motion_tx_diagnostics` 记录最近一次发送检查和最近一次被 UART 驱动接受的提交，包含发布序号、遥控样本年龄、发布年龄和抑制位。发送检查中的 `source_age_ms`、`input_age_ms` 和 `publication_age_ms` 都按检查时刻计算；年龄为 `UINT32_MAX` 表示没有对应样本。驱动接受提交只表示启动了 DMA 发送，链路是否收到应查看底盘端。`gimbal_cycle_state.motion_cycle.discarded_cycles` 统计指令计算跨过不同遥控样本而丢弃的周期。[uart_task.c](../src/gimbal/application/communication/uart_task.c) 的 `gimbal_link_diagnostics_snapshot` 把 UART 硬件接收错误、DMA 提交错误、CRC 错误和运动发送诊断汇总为一个快照；底层计数符号仍保留给调试器。

底盘的 `chassis_link_status.fresh` 表示近期收到可接受的板间帧，包括抑制运动的帧。`operator_motion_inhibited` 保留最近一次有效帧的抑制位，当前原因以每拍更新的 `chassis_move.motion_link` 为准。

发送使用 52 字节命令帧，遥控抑制状态复用原 `sit_flag` 保留字节。CRC 字段占用帧头后的 2 字节对齐空隙，帧长不变，但旧固件的零填充帧会被新版接收器拒绝，**必须同步升级云台和底盘**。每拍发布的是完整命令帧、运动快照和诊断的统一副本；UART 只按门控决定是否提交，不再把第二套运动对象叠加到该帧上。回传姿态、显示状态等非运动字段和最终运动字段都来自同一个周期发布。

`python tests/run.py` 现已包含：

- [周期测试](../tests/host/gimbal_cycle.c)：只编译周期核心，用显式状态、显式 IMU/自瞄/操作者输入、运动样本和时间检查模式迁移、重置、运动抑制与统一帧发布；不链接 RTOS、CAN、射击或板级驱动。
- [运动通信测试](../tests/host/gimbal_motion_link.c)：覆盖冷启动、时钟回绕、指令计算跨样本、旧快照拦截、重连回中和 UART 拒绝提交。
- [操作者输入测试](../tests/host/gimbal_operator.c)、[指令测试](../tests/host/gimbal_command.c)、[射击状态测试](../tests/host/gimbal_shoot.c)、[模式状态测试](../tests/host/gimbal_mode.c)、[顺序快照和发送门控测试](../tests/host/gimbal_link_tx.c)、[遥控与运动成对快照测试](../tests/host/gimbal_remote_snapshot.c)、[统一链路诊断测试](../tests/host/gimbal_link_diagnostics.c)、[协议样本测试](../tests/host/gimbal_remote_input.c)、[USART6 中断测试](../tests/host/remote/gimbal_remote_isr.c)以及双板 [串口帧测试](../tests/host/uart.c)。
- 顺序快照、成对快照和统一诊断测试使用模拟临界区，只验证锁范围、成对读取、门控和计数汇总，没有注入真实任务抢占；USART6 中断测试使用假 DMA 寄存器。接收中断测试同时编译 VT03 和 ET08A 两种配置。

这些测试不能证明真实 USART6 中断优先级、FreeRTOS 抢占、长期运行、实际板间延迟或 ET08A 射频链路。驱动接受提交也只表示启动了 DMA，对端是否收到仍需查看底盘记录或总线波形。
