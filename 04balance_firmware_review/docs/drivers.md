# 双板设备接口与验证

## 修改入口

| 需要调整的内容 | 入口 | 负责的工作 |
| --- | --- | --- |
| CAN 外设与邮箱 | [bsp_can.h](../src/common/bsp/boards/bsp_can.h) | 只交付标准数据帧，发送返回值表示是否入队。板级接收回调在中断内执行 |
| 总线与 ID | [底盘](../src/chassis/board/chassis_can_map.h) · [云台](../src/gimbal/board/gimbal_can_map.h) | 保持两板各自的 CAN1、CAN2 接线与消息分配 |
| 电机协议 | [公共电机驱动](../src/common/drivers/motor/) | DJI 电流打包和反馈、达妙 MIT 与回执、海泰和领控历史发送格式。无 HAL 或 RTOS 依赖 |
| 反馈路由、确认、统计 | [底盘服务](../src/chassis/service/can_service/) · [云台服务](../src/gimbal/service/can_service/) | 按总线分发、维护反馈、关联离线检测、记录入队失败。达妙模式与重试在 joint_drive.c |
| 关节协同 | [motor_cmd.c](../src/chassis/service/motor_cmd.c) | 保留四关节确认、清错、使能和分组发送顺序。先发 1、3，再等 1 tick，发 2、4 和轮毂 |
| IMU | [底盘采集](../src/chassis/drivers/imu/imu_acquisition.h) · [云台采样](../src/gimbal/drivers/imu/gimbal_imu.h) | 底盘由数据就绪中断触发 DMA，云台使用同步采样与自己的标定。寄存器定义与 IST8310 在[公共目录](../src/common/drivers/imu/) |
| 板间串口 | [bsp_link_uart.h](../src/common/bsp/boards/bsp_link_uart.h) · [收帧器](../src/common/protocols/robot_link_rx.h) | USART1 逐字节接收，错误时清理半帧。云台 DMA 复制发送，忙时拒绝覆盖。命令和裁判帧保留 52/8 字节，载荷使用 CRC16，旧零填充帧不兼容 |
| 电源与显示 | [超级电容](../src/chassis/drivers/power/) · [OLED](../src/chassis/drivers/display/) | 超级电容报文转换，显示器驱动与字库 |

## 底盘一拍数据

[控制任务](../src/chassis/application/runtime/chassis_task.c) 顺序取得板间指令、姿态和电机反馈，再调用 [chassis_observer_update](../src/chassis/module/estimation/chassis_observer.c)、chassis_step 和 chassis_motor_send。每组数据分别复制，各设备仍按各自到帧时间采样。

- [motor_feedback_t](../src/chassis/module/state/motor_feedback.h) 包含四个关节的位置、速度、力矩、状态、序号和毫秒时间戳，以及轮速、电流、偏航角与对应的 RTOS tick。控制任务编译期要求 1 kHz tick。关节使用 HAL 毫秒时钟，轮毂和偏航使用 RTOS 时钟，分别计算帧龄。
- 观测模块只读快照。旧云台任务仍保留只读反馈指针，供原有代码兼容使用。新代码优先采用快照。
- 底盘 IMU 采集先同步读取初值，运行期在 DMA 完成时复制有效载荷，姿态任务在收到陀螺仪通知后取最新样本。加速度帧保持 9 字节，跳过两字节前缀，只取三轴的 6 字节。原来的传感器时间字段在该帧中不完整，不再解析。温控仅随新温度样本更新。
- 底盘沿用两条 CAN 总线都可更新 0x201、0x202 的逻辑，最后到帧生效。若新车型在两条总线上分配了同 ID 的不同设备，应拆分缓存和路由。
- 云台 0x207、0x208 各有独立的反馈槽。现有检测表没有专属摩擦轮检测项，两路反馈不再更新拨弹电机或陀螺仪的在线时间。旧版板间 CAN 发送在邮箱满时计数返回。

## 验证边界

在固件根目录运行 `python tests/run.py`。主机测试使用模拟 HAL 和 RTOS 运行双板实际 CAN 回调、底盘 IMU 采集和串口收发，另行验证电机协议与采样接口脱离 HAL 的编译。追加 `--firmware` 会全量重建底盘与云台。

主机用例无法验证实车的中断时延、采样频率、总线负载与任务栈余量。上板复核时关注 DMA2 Stream2 和数据就绪中断的抢占优先级均为 5、姿态样本新鲜度、关节回执与拒发计数、板间串口错误计数和控制周期波动。更改中断优先级后应重新检查采集互斥假设。

## 迁移说明

原 components/devices 下的设备文件迁入各板或公共 drivers，底盘 gimbal_motor.h 归入 module/state。云台 can_receive.h 由 service/can_service 提供。旧 CAN 头文件中海泰和领控的发送入口移至 legacy_drive.h，达妙发送入口移至 joint_drive.h。底盘观测代码改用 chassis_motor_snapshot，原始关节和轮毂数组不再公开。依赖旧目录、内部符号、结构体偏移或 ELF 地址的调试脚本需要对照新固件更新。
