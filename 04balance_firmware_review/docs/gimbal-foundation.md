# 云台基础组件

[源码索引](architecture.html#board-index) · [组件清单](../cmake/GimbalSources.cmake) · [公共声音](sound.md)

这轮调整覆盖客户端显示类型、通用内存池和两板共用的声音模块。任务主循环、控制指令、遥控协议与控制参数均保持原状。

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

## 底盘运动指令的遥控失效保护

云台会独立记录带校验的遥控帧是否到达、底盘运动通道是否有效，以及帧间是否断流超过 100 ms。[运动周期模块](../src/gimbal/module/gimbal_motion_cycle.c) 接收一次指令计算前后的遥控样本序号。序号变化时保留上一份完整运动快照，并回退本拍对工作腿高的修改。UART 发送前复查当前遥控状态、发布周期时效和生成快照时的样本时效。遥控掉线期间，板间链路仍发送帧，底盘保留最近有效的平衡支撑模式和腿高，清除平移、旋转、跳跃、攀爬和自救请求，并暂停自动跟随和新的启动。进行中的行为沿用底盘各自的退出条件。

恢复通信后须检测到摇杆回中、底盘动作键释放，才恢复传递运动指令。底盘冷启动的失能档确认仍按原有使能流程处理。100 ms 门限来自现有底盘板间超时值，尚未用实车测量遥控间隔或停稳时间。

调试器中 `gimbal_motion_tx_blockers` 记录最近一次提交尝试。位值 1、2、4 分别表示未收到样本、遥控超时、样本无效。位值 8、16、32、64、128 分别表示等待回中、运动指令无效、快照或其输入样本已过期、快照生成后遥控故障序号发生变化、尚无运动发布。位值可叠加。

`gimbal_motion_tx_diagnostics` 分别记录最近一次提交尝试和最近一次被 UART 驱动接受的提交，包含发布序号、遥控样本年龄、发布年龄和抑制位。年龄为 `UINT32_MAX` 表示没有对应样本。驱动接受提交只表示启动了 DMA 发送，链路是否收到应查看底盘端。 `gimbal_motion_cycle.discarded_cycles` 统计指令计算跨过不同遥控样本而丢弃的周期。

底盘的 `chassis_link_status.fresh` 表示近期收到可接受的板间帧，包括抑制运动的帧。`operator_motion_inhibited` 保留最近一次有效帧的抑制位，当前原因以每拍更新的 `chassis_move.motion_link` 为准。

发送使用原 52 字节帧，遥控抑制状态复用原 `sit_flag` 保留字节。旧云台发送的零值与新版底盘兼容。旧底盘只能读到清零后的运动指令，识别遥控失效状态需要两板升级。快照覆盖底盘运动字段，回传姿态、显示状态和其余链路字段沿用原有路径。

运行 `python tests/run.py` 可回放冷启动、时钟回绕、指令计算跨样本、旧快照拦截和重连回中。52 字节帧回环还覆盖 UART 拒绝提交时，底盘继续按最近接收帧判断，直到收到下一份抑制帧或板间超时。主机运行使用显式时间与提交结果，不能复现实际 FreeRTOS 调度或硬件中断时序。
