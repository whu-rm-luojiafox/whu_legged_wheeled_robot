# drive06-v2 输入输出与验证边界

## 输入来源

[rl_task.c](../firmware/rl_task.c) 从 04 的 chassis_step 结果取 reference.speed_m_s、reference.yaw_rate_rad_s、reference.height_m。保留 04 的运动解析、状态估计和模式判断。在 06 仿真中由策略输出平衡与轮腿伺服目标。F407 工程保留传统计算作对照，只读观察新目标。不会发出电机指令。

[drive.py](../rl/end_to_end/drive.py)、[drive_env.py](../rl/end_to_end/drive_env.py) 和 [rl_io.c](../firmware/rl_io.c) 按同一布局构造向量。以 50 Hz 采样，H 帧从最旧到最新拼接。输入 float32 长度 25H + 3。H=5 时最后一帧从 100 开始，首末间隔 80 ms。初次使能复制首帧，禁止把失效前的历史接到新一段。任务周期超限、数据失效和进入独立技能都会清空或切换状态。现场动作是否真实可用由 has_applied 标记。

| 帧内下标，从 0 开始 | 物理意义 |
|---|---|
| 0–2 | 机体系陀螺 x、y、z，rad/s |
| 3–5 | 按模型约定的重力特征 sin(pitch)、cos(pitch)cos(roll)、cos(pitch)sin(roll) |
| 6–9 | 左一、左二、右一、右二关节角，rad |
| 10–15 | 左一、左轮、左二、右一、右轮、右二的角速度，rad/s |
| 16–18 | 有符号车速 m/s、偏航角速度 rad/s、腿长 m。限幅 ±2.2、±8、0.17 至 0.34，每拍最多改变 0.03、0.08、0.0015 |
| 19–24 | 上拍实际执行的六个伺服目标，顺序同 10–15。无记录时取实测关节角和零轮速 |
| 末尾 3 个，仅一次 | 轮编码器平均角与积分参考的差乘 0.068 m，目标减实际的偏航误差折返到 ±π，限速后平移和旋转均为零的指示位 |

行驶时每拍把里程参考向实测方向修正 2.5%，避免加速欠程导致持续超调。直线停车过零时重新锚定，纯旋转时重置平移参考。此处使用的是策略局部误差，未直接复用 04 所有航向和位置锁定状态。04 的传感器时间戳、左右符号、关节机械零位、轮端真实比例及锁定切换仍需带日志核实。关节角暂按 DM2−0.7396、DM1+0.7798、−DM4−0.7396、−DM3+0.7798。C 回放是合成信号测试，不能验证这些机械参数。

## 网络和命令

[history_policy.py](../rl/end_to_end/history_policy.py) 中的历史编码器对 25H 个归一化分量做 32 单元 Tanh 隐层，估计按偏航对齐的前向、侧向和世界竖直速度。额外三列在估计器中置零，当前帧、三项误差和预测速度经左右镜像变换进入共享 24→48→48→3 的网络。估计器用仿真速度单独监督，Actor 不向估计器反传 PPO 梯度。Critic 额外收到 15 个量，包括真实速度 3、环境参数 4、腿长 2、执行器力矩 6。Critic 和真值不导出。

输出 motor_targets[6] 为两侧各两个关节位置 rad 和一个轮端角速度 rad/s，排列同帧内 10–15。网络内部以 0.229 m 半轮距和 0.068 m 半径计算差速参考，再叠加策略残差。没有外部第二次提速。MuJoCo 位置伺服使用 240 和 4，轮速增益 0.45。每 1.25 ms 更新 24 V 8009P 和 M3508 + XROLL 的正负力矩包络。参数来自 [motor_limits.py](../simulation/motor_limits.py) 的估计，未测齿轮效率、压降、温度、电池总功率或氮气弹簧的真实力程曲线。

## X-CUBE-AI 只读路径

1. ai_network_create_and_init 初始化网络和静态激活区。ai_network_inputs_get / ai_network_outputs_get 获取运行库拥有的输入输出缓冲。
2. rl_publish 快照，rl_encode 排列观测，memcpy 到 in->data。调用 ai_network_run(net,in,out)，成功批数应为 1。从 out->data 复制六个 float，检查有限性。
3. 首 12 帧用固定样例自检，失联时回到样例并清掉 live_valid。只读版本没有执行过 RL 输出，上一拍目标采用代理值，rl_diag.proxy_action 标记此差异。必须在闭环联调前接入真正执行后的目标。两个 CAN 控制器为静默模式，bsp_can_send 无发送实现。
4. DWT 统计含输入输出复制的推理周期，rl_diag.max_cycles / hclk 可换算时间。另看 late、max_age_ms、faults 和 stack_words。设计主频 168 MHz，20 ms 对应 336 万个周期。尚未采集板上最坏推理时间、总调度抖动或任务实际高水位。不能从 MACC 或桌面推理耗时判定板端达标。
