# STEP 02 · 人工触发上台阶

[慢放对照视频](../results/step_comparison.mp4)　[运行说明](../README.md)　[选用权重和落地参数](../rl/step.json)

## 选型

本车在 2.0 至 2.2 m/s 直线接近 20 cm 单级台阶时，优先选择主动起跳。原高度向前冲时，车体可能先于轮胎触阶。把车架预先抬到 34 cm 可以改变首撞位置，但仍存在磕底和较大的姿态变化。主动跳使车体在立面前开始上升，再把双轮提到台面上，运动更连续。6 和 10 cm 复用同一技能，抬轮量偏大，尚未针对小台阶最小动作和能耗调优。

### 查阅依据与实际采用部分

* [CTBC 项目及实机视频](https://ctbc-for-wheeled-bipedal-robots.github.io/) 展示接触检测、选择抬腿和强化学习控制。可以借鉴触阶判定和前馈引导。这里的接触对照是简化的本车收腿方案，不能用来评价别人训练好的 CTBC 网络。
* [SPR 战队说明](https://bbs.robomaster.com/article/1884251) 将蹭台阶检测和主动跳姿态控制分开。04 本身也有独立的 climb_flag 和 jump_flag，慢速接触模式留作后续研究。
* [Ascento 论文](https://arxiv.org/pdf/2005.11435#page=4) 把靠近、预压、测距触发、腾空收腿和落地恢复分段处理。借鉴其时序，当前以仿真距离辅助操作，尚无实车测距输入。
* [复旦跳跃配置](https://github.com/yly-true/fudan_rl_wheel_leg/blob/8204e853dfd2ed06d85a322e1a998c3d20a3be2c/jump/wheel_legged_gym/envs/base/legged_robot_config.py#L183-L211) 提供起蹬、收腿和姿态奖励思路。[华工的来速配置](https://github.com/scutrobotlab/wheeled-legged_RL/blob/b8ff79f3df855faf9dc92f4a282bd80c42649466/source/agent_tasks/agent_tasks/direct/wheelbipe/wheelbipe_V14/cfg_utils.py#L281-L311) 及 [stair 状态机](https://github.com/scutrobotlab/wheeled-legged_RL/blob/b8ff79f3df855faf9dc92f4a282bd80c42649466/source/agent_tasks/agent_tasks/direct/wheelbipe/state_machines/stair.py#L258-L299) 启发了速度分组、双轮支撑时间和终止条件。

## 原因和修改

原版 0、8、9、J 仍是固定 1.05 m/s 的控制器，Shift 不会提高台阶速度。原始轮缘起始间距约 2.13 m，提示仅约 0.34 秒。在内存中仅把速度改为 2.2 m/s 时，第 55 拍按 7 可以排队，约第 69 拍到达预压点时指令只爬到 2.07 m/s，第二次满速检查会丢弃请求。旧预压长达 0.8 秒，2.2 m/s 匀速时要走 1.76 m，已经超过固定的 1.32 m 预压起点。

* 标准场地将起跑至边沿距离设为 5.4 m。J 起点向后延伸，沿用原来同一块 CAD 路面。0、8、9、J 与 1、F 共用 DRIVE H5，不因靠近台阶自动减速。只有操作者按 7 才进入排队。重复按键不会叠加。松 W、转向、失能或超时可取消，过晚和状态不稳给出提示。
* 触发位置由速度和当前腿长决定。排队期间继续更新原 DRIVE 历史，距预压点约 1.45 m 开始提示。预压开始后松 W 表示落地制动，保留已开始的收腿和蹬伸。过早松开会取消排队。所有阶段连续推进物理状态。训练的离线起始样本不用于界面切换。
* 标准场景和 J 的距离来自已知几何。F 沿左右轮路径读取仿真高度场寻找可用台缘，适用范围有限。按键处理见 [live_control.py](../rl/end_to_end/live_control.py) 和 [step_assist.py](../rl/end_to_end/step_assist.py)。这些场地信息仅用于仿真提示、预压时机与判分，未进入 Actor。实车若要同等排队辅助，仍需台缘距离来源和标定。
* J 可用台面长约 2.08 m。松开 W 后，短台面分支在蹬伸动作的第 14 拍选择制动参数，再交回 DRIVE。此时限前需要松 W，界面建议在预压阶段松开。CEM 在原生 MuJoCo 优化了着地时的关节、轮速修正和回交后的减速参数。只有真实松键才制动。未覆盖所有斜向来车、不同角度、连续多级台阶或过迟松键。

## 重训方法

[训练脚本](../rl/end_to_end/train_step.py) 使用 MJLab、MuJoCo Warp 和非对称 PPO，在模拟台阶上训练独立的反馈修正网络。范围为起蹬、收轮、越棱与着地，预压沿用平地技能，原有 CEM 蹬伸轨迹作为动作先验。网络控制共同摆角、伸缩差动和轮速的修正量。没有训练一个从图像决定何时按键的端到端模型。

* [初始状态采样](../rl/end_to_end/step_bank.py) 从 96 次连续仿真记录预压后的关节和速度。GPU 中随机化速度档、初始腿长、离边沿间距、摩擦、弹簧推力、扭矩折减和观测噪声。每拍 20 ms，16 个物理子步，每子步更新力矩包络。奖励含越棱净空、双轮支撑、姿态、速度保持和动作平滑度，惩罚非轮触地及撞棱。GPU 的圆柱和箱体接触存在单点限制，另用原生 MuJoCo 验收。
* [STEP Actor](../rl/end_to_end/step_skill.py) 有 40 个输入，包括 14 个阶段编码、最近 3 帧每帧 8 个本体信号、指令车速和起始腿长。特征包括俯仰、俯仰角速度、左右同名关节平均角度和角速、轮速残差、侧倾。网络 40→48→32→3，在 28 拍动作中每 2 拍推理一次。Critic 另外使用真值位姿、速度、场地、动力和碰撞标志。落地后由 H5 继续平衡。
* 首轮训练第 62 轮遇到非有限梯度中止。保留第 60 轮有效权重，增加异常回合检查、概率比数值保护和非有限梯度检查后继续微调 120 轮。两段选用的训练循环共 46,080 个并行仿真回合位置，耗时约 210 秒，未计状态采样、编译、CEM 和评估。第二段有 2 个异常回合从更新中剔除，原始日志在 [step01](../runs/step01/metrics.jsonl) 和 [step02](../runs/step02/metrics.jsonl)。第 120 轮用于预览。初始轨迹本身已有一定越障能力，整体改进还来自触发、速度适配和落地控制，不能都归因于 PPO。
* [X-CUBE-AI 单网分析](../results/step_st/network_analyze_report.txt) 得到 3,635 参数、4,465 MACC、14,540 B 权重和 352 B 激活区。[112 帧 ONNX 与 PyTorch 回放](../results/step_policy.log) 最大归一化输出差小于 9e−8。未把新网络接入固件，未测试双网同时驻留、板上时延和闭环实车。

## 对照方法与数据

[接触式 120 回合](../results/contact_baseline.json) 和 [主动跳 24 回合](../results/active_final.json) 使用 5.4 m 跑道，起始设定 22 cm，摩擦 1.0。每组为两个速度和四个相同初态种子。接触式用理想仿真触阶事件在下一控制拍收腿。以下记录短窗中达到支撑要求的次数，允许此前有磕碰。

| 方式 | 6 cm | 10 cm | 20 cm | 曾有非轮碰撞 |
|---|---:|---:|---:|---:|
| 直接驶过 | 2/8 | 0/8 | 0/8 | 24/24 |
| 22 cm 触阶后收腿 | 6/8 | 1/8 | 0/8 | 24/24 |
| 28 cm 触阶后收腿 | 4/8 | 1/8 | 0/8 | 24/24 |
| 先升 34 cm，140 ms 收腿 | 3/8 | 2/8 | 2/8 | 24/24 |
| 先升 34 cm，300 ms 收腿 | 5/8 | 1/8 | 2/8 | 24/24 |
| 按 7 主动跳 | 8/8 | 8/8 | 8/8 | 0/24 |

按每 1.25 ms 物理子步判定。短窗从首次触阶观察 1.6 秒，在任意 300 ms 内，双轮同时在台面上受力各大于 1 N 的占比至少 80%，单次间断不超过 10 ms，倾角小于 10°，窗口内无非轮接触。主动组没有撞立面，最大倾角 7.67°，落稳确认中位数约 0.60 秒，已含 300 ms 观察时间。若要求短窗内双轮连续受力 300 ms 毫无中断，两类方法都为 0 次，不能把短窗通过解读为持续静止。

[标准台阶扩展](../results/step_platform.json) 和 [公路调参回归](../results/step_road.json) 各场景 32 组，覆盖两档速度、四种腿长和四种摩擦与按键时机组合。标准 96/96，公路 32/32。在预压开始后继续观察 4 秒，要求未触体、未撞立面、峰值倾角小于 25°、结束倾角小于 6°、两轮在台面且达到支撑要求。两组还均出现了至少 300 ms 完全连续的双轮受力。这是更长的观察期，不能与上表的短窗混算。

[独立复测](../results/step_holdout.json) 更换为未参与本轮调参的四组初态种子、摩擦、按键时机组合。标准 6/10/20 cm 各 32/32，20 cm 最大倾角 9.63°。红方公路 29/32。3 次失败都在 2.2 m/s，均出现非轮接触，其中一次越过短平台末端。2.0 m/s 公路通过 16/16。速度、碰撞和力矩均为模拟结果。通过条件未要求最终速度为零。

## 复测入口

从 rl/end_to_end 使用 README 指定的 MJLab Python。训练使用新标签，预览权重不会自动切换。

```powershell
& $py check_step_keys.py
& $py check_step_policy.py
& $py evaluate_step.py --course J980 --holdout --dest another_check
& $py eval_active_step.py runs/step02/step_120.onnx results/active_repeat.json
& $py compare_contact.py
& $py record_step_comparison.py
& $py explore.py --smoke
& $py train_step.py --tag my_step --init step01/step_60.pt --std .066 --lr .00025 --n 256 --iters 120
```

重新采样用 step_bank.py。公路制动搜索用 fit_road.py step02/step_120.onnx 2.2 --refine 和对应的 2.0 档，依赖第一轮 robust 参数，搜索输出不自动覆盖 rl/step.json。旧控制器对照通过 open_simulation.cmd --baseline 启动。
