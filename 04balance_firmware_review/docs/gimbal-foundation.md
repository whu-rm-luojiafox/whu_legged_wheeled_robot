# 云台基础组件

[源码索引](architecture.html#board-index) · [组件清单](../cmake/GimbalSources.cmake) · [公共声音](sound.md)

本文前半部分的客户端显示类型、通用内存池和两板声音模块保持不变。本轮继续拆分云台周期与状态，补上遥控输入设备选择、整帧交接和对应主机验证；控制参数和主要控制顺序未改。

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

## 云台周期、状态与整帧交接

- [gimbal_task.c](../src/gimbal/application/gimbal_task.c) 只保留 RTOS 入口、初始化、输入快照读取和周期延时。[gimbal_cycle.c](../src/gimbal/application/gimbal_cycle.c) 负责一拍中的射击调用、指令生成、运动保护、模式更新、反馈刷新、俯仰参考与控制计算以及 CAN 输出。主机可注入输入、传感器、射击和 CAN 回调后回放这一周期。
- 初始化计时移到 [gimbal_mode_state_t](../src/gimbal/module/gimbal_mode.h)，自动瞄准和键控使能位于 `gimbal_run_state_t`。射击计时、连发和摩擦轮状态移入 `shoot_control_t`；射击状态不再以公开可写全局变量或文件级零散变量保存。`gimbal_control` 和 `chassis_data` 仍保留为调试符号，但不再提供可写指针接口。
- 其他任务读取云台状态时使用 `gimbal_state_snapshot`。窗口只包含累计偏航、俯仰、模式、自瞄使能和发布序号，读取在临界区完成。`get_gimbal_data` 和 `get_chassis_data_point` 已移除。
- [整帧发布器](../src/gimbal/application/communication/gimbal_link_tx.c) 在每拍末尾保存一份完整的 48 字节 `chassis_data_t`。`uart_task` 在一个临界区中取得整帧，再调用运动保护写入发送前的运动覆盖。非运动字段不再从多个时刻拼接；运动字段仍可能被发送前的失效保护有意替换。
- 遥控输入改为 `remote_input_t`：16 个通道、8 个拨杆、能力位、有效性和样本序号。公共头文件不再依赖 BSP 或板型。云台用 `GIMBAL_REMOTE_DEVICE` 在 VT03 和 ET08A 解码器之间切换，细节和未验证项见[输入设备说明](input-devices.md)。

## 底盘运动指令的遥控失效保护

云台会独立记录带校验的遥控帧是否到达、底盘运动通道是否有效，以及帧间是否断流超过 100 ms。[运动周期模块](../src/gimbal/module/gimbal_motion_cycle.c) 接收一次指令计算前后的遥控样本序号。序号变化时保留上一份完整运动快照，并回退本拍对工作腿高的修改。UART 发送前复查当前遥控状态、发布周期时效和生成快照时的样本时效。遥控掉线期间，板间链路仍发送帧，底盘保留最近有效的平衡支撑模式和腿高，清除平移、旋转、跳跃、攀爬和自救请求，并暂停自动跟随和新的启动。进行中的行为沿用底盘各自的退出条件。

恢复通信后须检测到摇杆回中、底盘动作键释放，才恢复传递运动指令。底盘冷启动的失能档确认仍按原有使能流程处理。100 ms 门限来自现有底盘板间超时值，尚未用实车测量遥控间隔或停稳时间。

调试器中 `gimbal_motion_tx_blockers` 记录最近一次提交尝试。位值 1、2、4 分别表示未收到样本、遥控超时、样本无效。位值 8、16、32、64、128 分别表示等待回中、运动指令无效、快照或其输入样本已过期、快照生成后遥控故障序号发生变化、尚无运动发布。位值可叠加。

`gimbal_motion_tx_diagnostics` 分别记录最近一次提交尝试和最近一次被 UART 驱动接受的提交，包含发布序号、遥控样本年龄、发布年龄和抑制位。年龄为 `UINT32_MAX` 表示没有对应样本。驱动接受提交只表示启动了 DMA 发送，链路是否收到应查看底盘端。 `gimbal_motion_cycle.discarded_cycles` 统计指令计算跨过不同遥控样本而丢弃的周期。

底盘的 `chassis_link_status.fresh` 表示近期收到可接受的板间帧，包括抑制运动的帧。`operator_motion_inhibited` 保留最近一次有效帧的抑制位，当前原因以每拍更新的 `chassis_move.motion_link` 为准。

发送使用原 52 字节帧，遥控抑制状态复用原 `sit_flag` 保留字节。旧云台发送的零值与新版底盘兼容。旧底盘只能读到清零后的运动指令，识别遥控失效状态需要两板升级。每拍发布的是完整底盘指令帧；UART 先取得整帧，再在发送前按运动保护覆盖运动字段。回传姿态、显示状态等非运动字段来自同一拍，运动字段的安全覆盖是独立的一次判断。

`python tests/run.py` 现已包含：

- [周期回放](../tests/host/gimbal_cycle.c)：用假输入、IMU、射击和 CAN 回调检查模式迁移、重置、周期顺序和完整帧发布。
- [运动通信测试](../tests/host/gimbal_motion_link.c)：继续覆盖冷启动、时钟回绕、指令计算跨样本、旧快照拦截、重连回中和 UART 拒绝提交。
- [模式状态测试](../tests/host/gimbal_mode.c)、[射击状态测试](../tests/host/gimbal_shoot.c)、[整帧交接测试](../tests/host/gimbal_link_tx.c)、[协议样本测试](../tests/host/gimbal_remote_input.c)和 [USART6 中断测试](../tests/host/remote/gimbal_remote_isr.c)。
- 接收中断测试在默认 VT03 和 ET08A 两种编译下运行，但使用假 DMA 寄存器；周期测试也使用显式输入和外部回调。

这些测试不能证明真实 USART6 中断优先级、FreeRTOS 抢占、长期运行、实际板间延迟或 ET08A 射频链路。驱动接受提交也只表示启动了 DMA，对端是否收到仍需查看底盘记录或总线波形。
