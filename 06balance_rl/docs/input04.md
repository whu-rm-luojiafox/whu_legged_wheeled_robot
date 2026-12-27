# F407 原 04 操作输入与 H5 旁路验证

本轮核对原云台板下发的控制请求、底盘本地判定、各路反馈和 H5 推理。**底盘 CAN1 与 CAN2 均为静默接收，禁止发送电机命令。板端 ON 只表示收到了使能请求。此版本不能驱动起立、平衡、行驶或跳跃。** 固件中的 UART、传感器和诊断任务仍在运行。其他设备的行为不受这份底盘程序控制。

## 本次文件与条件

* [本次 HEX](../firmware/build/input04/rl_observer.hex) 与 [ELF 符号文件](../firmware/build/input04/rl_observer.elf) 位于 build/input04。build/chassis 下同名旧镜像不含这份记录布局。使用 04 的 balance_04 配置和 STM32F407IG 链接布局，HEX 自 0x08000000 开始。使用前核对板型、当前引导布局和可恢复的原机固件。程序不能代替原机运行，写入会覆盖原应用。
* 保留云台端的 04 协议。当前 04 使用 52 字节命令帧，包含 48 字节载荷和 CRC。旧云台若只发送零填充，帧长相同也无法通过验证。见 [04 帧定义](../../04balance_firmware_review/src/common/protocols/robot_link_frames.h)。
* 建议仅在底盘固定、动力执行部分隔离、独立逻辑供电的台架做第一轮输入检查。该条件下轮和关节可能没有数据，预期只能检查指令、IMU 和固定样例。不要以电机动作为验收目标。静默 CAN 不会应答 ACK。没有其他应答节点或电机需主动轮询时，不能指望收到持续反馈。参见 [ST RM0090 的 bxCAN 静默模式](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1085)。
* [构建校验](../results/host04_check/verified_image.json) 包含完整 SHA-256。HEX 和 BIN 逐字节对应，镜像没有链接 HAL_CAN_AddTxMessage、chassis_motor_init 或 chassis_motor_send，bsp_can_send 的机器码直接返回 0。静态 RAM 余 7360 字节，尚需实测调度及任务栈水位。

## 一轮采样

1. 使用上面的新镜像。保留现有云台板和遥控操作，收到有效 OFF、控制回中且底盘静止至少 150 ms 后，再通过原来的模式开关或 Ctrl 逻辑切一次 ON，随后回 OFF。若设备有电机输出或异常动作，中止测试，确认实际运行的固件和其他控制器。失能、断流、未就绪都不计为平衡。
2. 可单独做第二轮输入核对。在逻辑 ON 请求期间分别试 X、C、Z、G 点按与长按后松开、R 自救请求。没有动作是预期现象。回到 OFF 后先保持控制板通电。命令计数自上电累计，断电或复位会清空。
3. 接着用 ST-Link 读取，关闭其他占用调试器的程序。可让 Codex 直接读取，或运行 [read_input04.cmd](../read_input04.cmd)。该脚本使用 STM32CubeProgrammer 的 HOTPLUG 与 --upload 仅读取本次映像对应的 SRAM 区域，不下发写入、复位或擦除命令。参见 [ST UM2237](https://www.st.com/resource/en/user_manual/dm00403500-stm32cubeprogrammer-software-description-stmicroelectronics.pdf#page=117)。
4. 结果在 results/input04_board 的独立时间目录中。summary.json 包含上电以来计数、最近一帧和最近一次有效的实时输入输出，trace.csv 保存最近 96 个样本，watch.bin 是原始数据。环形记录通常每约 20 ms 留一条，动作、模式或链路变化时追加。若想看某个具体切换的波形，切换后尽快读取。长期计数和最近一次有效推理都保留到断电。AI 和底盘记录各有时间戳，按 tick 对齐。
5. 未连接 ST-Link 时只做主机检查。硬件读取成功后再给出现场结论。没有反馈时不补造传感器数据。

## 读数要点

| 字段 | 含义 |
|---|---|
| link、request_mode | link 为 0 已断流、1 正常、2 上游抑制。仅在 1 时解释请求，模式 0 OFF、1 ON、2 DEBUG。超时可保留旧 ON，不能单独看请求。 |
| logic_enabled、arm_blockers | 04 内部使能结果。阻塞位按位相加，1 链路、2 传感器或静止判定、4 指令未回中、8 未完成有效 OFF 等待、16 操作端抑制。 |
| recovery_stage | 0 IDLE、1 WAIT、2 SWING、3 RETRACT、4 BLEND、5 SYNC。无四路 MIT 就绪时，可能停在同步或转入等待。 |
| imu_fresh、wheels_fresh、joints、mit | 当前 IMU、双轮、四关节新鲜掩码、MIT 就绪掩码。关节与 MIT 分别为 0xF 才代表各自四路同时齐全。observed_joints 和 observed_mit 是历史按位并集。 |
| off、on、debug、jump_press、jump_release、jump_hold_ms | 观察到的模式进入次数和有效 ON 期间 G 的输入边沿及累计保持毫秒。重新连接时已有的按住电平不当作新按下。R 和遥控左键共享 recover_press。 |
| vx、vy、wz、height_cmd 和 speed_ref、turn_ref、height_ref | 原命令与 04 合成参考。A/D 对应横向命令，Q/E 对应转速。Z 原始高度 0.15 m，普通行驶目标限幅到 0.17 m。X/C 改变原始高度，不能按仿真 Z 的 0.22 m 解释。 |
| ai.source | 0 尚无记录，1 固定样例自检，2 传感器实时预览，3 同时满足 04 平衡观测条件，4 故障或无效。所有等级均无电机输出。 |
| ai.checks、live、balanced | 自检次数、实时计算次数、满足平衡条件的有效观测次数。实时预览要求请求 ON、指令链路与 IMU/轮/四关节数据有效，避开 G/R/F 请求。balanced 另查真实逻辑使能、双轮着地、正常平衡状态、起立结束、MIT 和时效。 |
| saved_frame、saved_historical、obs、targets | 保留最近一次有效实时观测。若已 OFF，当前可能为自检，历史快照仍可对照 ONNX。未取得实时快照时不显示样例为实车数据。上一拍策略动作没有执行，采用代理值。 |
| max_inference_ms、late、faults、stack_words | DWT 最大耗时含输入输出复制，需结合 20 ms 调度超期、故障和栈余量。stack_words 每 100 帧更新，初始零值待采样。 |

## 主机结果与复现

[原按键回环](../results/input04_host.json) 39 项通过，含 CRC、超时和掉线抑制。620 帧模拟观测的 C 和 Python 编码最大误差 3.25×10⁻⁶。[ST 主机验证](../results/host04_check/network_validate_report.txt) 的 120 组输出与参考最大绝对误差 3.81×10⁻⁶。额外用合成输入跑记录器、环形覆盖和读回解析。以上未包含实板测试、传感器机械标定、云台真实链路或策略驱动电机。

从 06 根目录执行下列命令可重建本次观察程序。常规 build/chassis 目录的旧二进制保持独立。

```powershell
$py='D:/StackForce/SimReady/training-data/environments/mjlab-1.6.0-cuda/Scripts/python.exe'
Set-Location firmware
cmake --preset chassis -B build/input04
cmake --build build/input04 --parallel 4
& $py -B test04/input04_host.py
& $py -B test04/watch_host.py
& $py -B test04/verify_input04.py
& $py -B check_io.py
```
