# 输入设备与界面分层讨论

[查看单页函数架构图（PDF）](input-architecture.pdf) · [高清图片](input-architecture.png) · [网页版与来源链接](input-architecture.html)

本文面向输入显示、日志和菜单。云台接收由 [板级驱动](../src/gimbal/drivers/remote/remote_control.c) 维护 DMA，由 [协议解码器](../src/gimbal/drivers/remote/remote_input_codec.c) 生成设备无关输入快照。[应用层](../src/gimbal/application/communication/gimbal_remote_motion.c) 通过收帧通知记录底盘运动输入的有效性、来包时间和回中状态。

## 换设备时，哪些部分应该变

[公共头文件](../src/common/include/remote_control.h) 已不再包含 BSP、板型或帧长定义。它提供 `remote_input_t`，容纳 16 个通道和 8 个拨杆；`capabilities`、`channel_mask` 和 `switch_mask` 明确表示哪些控件存在，`valid` 与 `online` 区分本帧可用性和是否曾经收到过帧。读取通过 `remote_input_read` 复制，不暴露接收中断正在写入的对象。运行时用 `gimbal_remote_snapshot` 在同一个临界区同时取得遥控输入和对应运动状态，使底盘运动指令和有效性记录来自同一帧。云台应用再由 [gimbal_operator.c](../src/gimbal/module/gimbal_operator.c) 将其转换为有名字的轴、键、鼠标和拨杆动作，并锁存键控使能与自瞄状态；指令和射击模块不直接检查原始键位。

帧长和 USART 配置留在云台接收驱动内部：[remote_input_codec.h](../src/gimbal/drivers/remote/remote_input_codec.h) 按设备选择帧长，[gimbal_config.h](../src/gimbal/config/gimbal_config.h) 的 `GIMBAL_REMOTE_DEVICE` 是编译期切换入口。默认的 VT03/VT13 路径使用 21 字节帧、`0xA9 0x53` 帧头和 CRC16，与 [VT03/VT13 官方手册](https://rm-static.djicdn.com/tem/17348/RoboMaster%E8%A3%81%E5%88%A4%E7%B3%BB%E7%BB%9F%E7%9B%B8%E6%9C%BA%E5%9B%BE%E4%BC%A0%E6%A8%A1%E5%9D%97VT03%26VT13%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6.pdf#page=16) 所列图传协议相符。实车设备和对频状态仍需现场确认。

建议把输入面板依赖的内容限制为只读快照。界面只关心显示名称、控件类型、值、是否存在、有效性、采样时间和样本序号。缺少的控件显示为「不支持」，已经失效的值显示为「无数据」。这两个状态都不能用数值零替代。

| 发生变化 | 修改位置 | 保持不动 |
| --- | --- | --- |
| 同一协议的不同面板布局 | 设备描述中的控件名称、存在性与类型 | 协议读取和界面 |
| 同一接收机换了输出格式 | 对应格式的读取适配器与样本测试 | 只读快照和界面 |
| 新增一款面板，复用已有格式 | 新增描述文件、说明和示例样本 | 现有读取适配器 |
| 修改菜单行为或界面文案 | 菜单事件表、显示层 | 设备描述和读取适配器 |

以菜单「下一页」为例。设备描述将某个控件标记为翻页键，菜单在新样本中看到一次按下才翻页。长按、多次绘制同一帧、刚打开页面时已有按键按住，都不应连续翻页。界面不读取协议原始数组，设备层不保存当前页码。建议将同一型号的说明、描述和离线样本放在同一目录，让共用的格式读取代码独立复用。只有读取格式和控件能力均已覆盖时，换设备才有可能只改一处选择。

[主机菜单示例](../tests/host/menu_input.c) 用两组虚拟面板布局验证同一套「翻页、试听」事件。每种布局各自创建读取状态。两键同时按下时翻页优先。运行 `python tests/run.py` 可复现，示例只断言菜单事件，不播放声音，也不参与固件编译。

## 赛季资料

本次按 [RM 2027 高校系列赛机器人制作规范 V1.0.0，第 12–14 页](https://bbs-web-static.robomaster.com/fe96f58dd62543caa97436a233ec3aab1792048283121/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E7%B3%BB%E5%88%97%E8%B5%9B%E6%9C%BA%E5%99%A8%E4%BA%BA%E5%88%B6%E4%BD%9C%E8%A7%84%E8%8C%83%E6%89%8B%E5%86%8CV1.0.0%EF%BC%8820261015%EF%BC%89.pdf#page=12) 的 S17–S19 和表 2-3 整理。S19 限定了具体型号与 2.4 GHz 频段。相似的产品名称不能直接视为同型号。其他赛季须重新核对。

| 指定发射机 | 厂商资料中的接收端接口举例 |
| --- | --- |
| DT7 | [DR16 官方手册](https://cdn-hz.robomaster.com/documents/ec2c38c044f9b152282301101081539.pdf#page=19) 标注 DBUS |
| 富斯 i6X | [FS-iA6B 规格](https://www.flysky-cn.com/ia6bcanshu) 列有 PWM、PPM、i.bus、s.bus |
| 天地飞 ET08、ET08A、ET16S、ET16 | [ET08A 出厂套装说明](https://device.report/m/78ac300eb404f546fd58e6e649088326cbfbf63f5b528309c0efba8d86855e43.pdf#page=9) 列出 RF206S 接收机，支持 PWM、PPM 与兼容 S.BUS 的 W.BUS |

接收机举例仅用于说明接口差异，不代表队内实际配套型号、已验证组合或赛方指定接收机。[VT13 相机图传接收端](https://www.robomaster.com/zh-CN/products/components/detail/6136) 具有遥控功能，规则将其单列。

ET08A 在制作规范中属于参赛遥控器型号。云台现在可以通过 `GIMBAL_REMOTE_DEVICE_ET08A` 选择 25 字节 S.BUS 解码：通道索引 4～7 映射为 4 个拨杆（模式、暂停、左键和辅助），通道索引 0～7 标记为可用，鼠标和键盘能力位为空。ET08A 是 8 通道设备，原 VT03 的第 5 个拨杆 `s[4]` 无法提供；射击代码会用 `switch_mask` 忽略缺失的射击开关，不会把零值误当成新按下。该路径还不是已验证配置：RF206S 的 W.BUS 电平反相、实际波特率与校验位、通道顺序和三位拨杆阈值都需要实机对频确认。代码中的 100000 8E2、通道映射、992 中位值和阈值只是可检查的起始假设，不能替代示波器、接收机手册样本或实车记录。`remote_control_init` 会按选择结果重配 USART6，但电平反相仍取决于外部电路。中位值由 `GIMBAL_ET08A_CHANNEL_CENTER` 集中定义，换接收机输出格式时应先核对原始通道样本再调整。

| ET08A 检查项 | 当前证据 |
| --- | --- |
| 25 字节帧、通道位域、能力位和失控标志 | 主机样本测试通过 |
| USART6 参数重配代码路径 | 固件编译通过；未上板 |
| W.BUS 电平反相、实际波特率和校验位 | 未测 |
| 真实通道顺序、992 中位值和拨杆阈值 | 未测 |
| 真实中断时序、任务抢占、长期运行和板间延迟 | 未测 |

每份设备资料建议附发射机全名、接收机全名、固件版本、实际输出格式、厂商文档版本、可用控件、离线样本来源和验证状态。文档核对、样本回放、实物验证应分别记录。

## 当前离线验证

- [协议样本测试](../tests/host/gimbal_remote_input.c) 分别构造 VT03 和 ET08A 帧，检查通道、拨杆、能力位、CRC/帧头拒绝和失控标志。
- [操作者输入测试](../tests/host/gimbal_operator.c) 检查键鼠/拨杆到命名动作的映射、命令使能和自瞄锁存、缺失能力位和失控/无效样本。
- [遥控与运动成对快照测试](../tests/host/gimbal_remote_snapshot.c) 用模拟中断屏蔽验证同一次临界区读取的遥控输入和运动状态保持同一帧；测试不注入真实任务抢占。
- [接收中断测试](../tests/host/remote/gimbal_remote_isr.c) 用假 DMA 寄存器和真实 `USART6_IRQHandler` 检查两块缓冲切换，并在默认 VT03 与 `-DGIMBAL_REMOTE_DEVICE=2` 两种编译下确认只操作 USART6 的 DMA 句柄，不触碰 DMA1 Stream1。
- 这些测试不能替代真实 USART6 中断优先级、FreeRTOS 抢占、RF206S 电平和实车通信延迟。ET08A 仍需独立的对频与线束验证记录。
