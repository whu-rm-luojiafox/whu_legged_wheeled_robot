# V4 人工起跳与落地复测

[操作说明](../README.md) · [原基线](manual.md) · [当前清单](../rl/manual.json) · [控制器](../rl/end_to_end/manual_live.py)

默认窗口标题为 Manual jump V4。点按 7 发一次请求，保持 7 则每次落稳后再次请求，松 7 不会中止当前跳跃。保持 W 继续前进，松 W 请求停车。无距离阈值、地图选点或场景路线。没有启用主动避障。刚开始移动、腿长调整及不稳定姿态仍需准备，明显倾斜、转向、自旋、倒车、失能或恢复中不会直接发出第二个起跳动作。窗口显示当前等待原因。旧窗口需要重新打开才会加载新控制器。

## 故障记录

[原始接触日志副本](../results/v3_user_211025/last_contact.json) 和同一时刻的跳跃日志内容相同。它们只能确认一次事件，不能分别代表两张截图。F 赛场这段有约 1.5° 坡度。下面时间均为仿真日志时钟，控制采样 20 ms。

| 时刻 | 记录 |
|---|---|
| 58.94 s | 第一次按下 7，前进指令为零，腿长参考刚从 17 cm 开始向 22 cm 调整。 |
| 59.80 s | 第一帧起跳动作记录，比按键晚 860 ms。 |
| 60.00 s | 再次按 7，车辆已腾空，禁止空中再起跳。 |
| 60.26 s | 双轮在同一控制周期中恢复承载，轮速明显分叉。 |
| 60.36 s | 机身倾角约 21°。 |
| 60.54 s | 首次记录到车头接触，后续反复接触，峰值约 1.28 kN。该值是仿真接触点力，未作实车标定。 |

[离线重建](../rl/end_to_end/check_manual_replay.py) 从按键前和动作前两处初始化，此后连续积分。原日志缺少被动关节、求解器历史和部分速度，故为近似重建。V3 两次都出现车头接触，从按键前开始的重建在按键后 1.629 s 碰撞，与记录中的约 1.60 s 接近。V4 新增按键准备阶段完整物理状态日志，供下一次离线排查，不送入控制器。

## 训练与控制边界

* 冻结 DRIVE H5 与原有跳跃模型。使用 [256 个合成坡面及平地初态](../rl/end_to_end/bank_incline.py)，其中 192 个来自坡面，170 个经过低姿态调整。保留电机转速力矩包络、氮气弹簧和 1.25 ms 物理步长。随机朝向、摩擦、弹簧推力、输出折减和传感器噪声。
* [独立原地起跳与落地反馈训练](../rl/end_to_end/train_landing.py) 使用 MJLab、MuJoCo Warp、PPO、5 帧本体历史和非对称 Actor-Critic。新增 76 → 48 → 32 → 3 残差网络。控制周期 20 ms，网络每 40 ms 更新，使用相对标称本体运动的偏差、左右关节差、当前指令与动作阶段。额外真值只进入 Critic 和训练评分。重点考核腾空前俯仰角速度、落地姿态、非轮接触时长、双轮支撑和恢复速度。
* [训练日志](../runs/landing04/metrics.jsonl) 记录 RTX 4060 Laptop GPU 上的 384 个并行环境、100 轮、38,400 个训练回合，训练循环 176.59 s，不含采集、评测和调试。内部通过指标由 91.15% 到 97.92%。原生场地复测单列。原始 14 例中仅套用第 100 轮网络仍有 [5 例接触](../results/replay_l100.json)。
* [末段蹬地校准](../rl/end_to_end/fit_landing_push.py) 在合成起跳初态上用微扰回归拟合轮速修正，读取第 140 ms 的 IMU 和编码器，限制为 ±4 rad/s，持续 40 ms。数据来自合成地面，不读现场位置。新网络和回归校准只用于原地起跳。与此分开，前进加速转巡航时使用本体反馈修正前 9 帧轮速，以缩短等候。该项由控制逻辑完成，不能归功于新 PPO 网络。
* 未更改实际赛场几何、碰撞掩码、动力学参数、行驶权重、04、05 或 F407 固件。仅在仿真验证，未接入 CAN。新增网络及采样逻辑的单片机存储、时延、IMU 方向和噪声仍需单独验收。

## 按键时机独立于场地

[配对盲测](../rl/end_to_end/check_blind_step.py) 在出发前随机移动箱体，之后按时钟发 W、7 和松 W。重复使用相同初态及摩擦、气弹簧、偏航条件，平地与 6、10、20 cm 台阶各跑一遍。屏蔽地形查询，比较第一次物理接触之前的每一帧六路指令。记录中的距离只供事后分析。

| 实验 | V3 | V4 |
|---|---:|---:|
| [旧版](../results/blind_step_baseline.json) 与 [新版](../results/blind_step_feedback.json) 配对盲测 | 34/48 | 46/48 |
| 加速转巡航子组 | 0/12 | 12/12 |
| 发出动作之前已经碰到台阶 | 9 | 0 |
| 持续加速子组 | 10/12 | 10/12 |
| 两档匀速子组 | 24/24 | 24/24 |

36 组带台阶的输入在接触前与平地指令一致。V4 转巡航子组按键当帧发动作，最迟 178.75 ms 离地。两个失败都在 20 cm 台阶加速进场，一个在按键后约 109 ms 车头已碰到台缘，早于约 163 ms 物理离地。另一个轮胎磕到立面后失稳。即使当帧发指令，也不能保证任何距离都能通过。

[平地时间扫描](../results/manual_routes_transition.json) 为 100/100。按 W 后至少 460 ms 才按 7 的 84 例均在首个控制周期启动，离地约 161 至 181 ms。刚开始加速的 16 例有额外等待，最长约 545 ms。以上均为默认 22 cm 的直行测试，不含其他腿长的准备时间。

## 落地接触与失败项

[原生仿真测试](../rl/end_to_end/check_manual_replay.py) 在每个物理子步检查非轮接触，分开记录峰值倾角、恢复和轮胎支撑。下面的 74 例是调试与选型组，包括同一事件的两种近似初始化和附近 72 个扰动样本。30 例额外检查改用全圆随机朝向，初始种子不重叠。旧版原地对照关闭新增反馈，行进补偿对这些静止样本不生效。数量是仿真用例计数，不是比赛成功率。

| 样本 | 旧版机身接触 | 当前机身接触 | 当前通过 |
|---|---:|---:|---:|
| 两种日志重建 | 2/2 | 0/2 | 2/2 |
| 附近 17 cm 初始腿长 | 23/24 | 3/24 | 21/24 |
| 附近 22 cm 初始腿长 | 6/24 | 1/24 | 21/24 |
| 附近 28 cm 初始腿长 | 4/24 | 2/24 | 22/24 |
| 以上合计 | 35/74 | 6/74 | 66/74 |
| 额外全朝向 | 11/30 | 2/30 | 27/30 |

* 见 [旧版前 47 例](../results/replay_wide_before.json)、[后 27 例](../results/replay_unseen_before.json)、[V4 候选全组](../results/replay_reduced.json) 及 [启用后日志重建与附近复测](../results/replay_actual_v4.json)。两种重建峰值倾角由 23.35°、19.48° 变为 18.52°、9.19°。其中低姿态按键到动作仍需 860 ms。新增残差和轮速校准后共有 [4/47](../results/replay_wide_push.json) 和 [8/27](../results/replay_unseen_push.json) 次非轮接触。再用[合成网格试验](../results/touchdown_grid.json)比较空中伸腿时序，选用两个 60 ms 段的髋膝差动修正 +0.11、−0.055 rad，总非轮接触降到 6/74。左右腿差动试验未启用。此处的改进包含学习和本体控制校准。
* [全朝向旧版](../results/replay_yaw_before.json) 与 [新版](../results/replay_yaw_v4.json) 的第 99 号样本按键时已失稳，未启动跳跃，按键后第一个物理子步已有尾部接触。将它计入整组失败。新版另有一次起跳后磕头，一次仅倾角超标。剩余问题包含偶发尾撑和一侧先触地后的偏航、横滚冲击。
* [路线回归](../results/manual_routes_v4.json) 79/88，[附加回归](../results/manual_routes_v4_extra.json) 27/45。长按五跳 9/9。6、10 cm 单级 12/12。20 cm 单级两向巡航固定按键时机 16/16。中心两级单跳 6/16，连续过两级 0/16。高速短公路仍有 1 次驶离台面。固定按键组的成功不能代表任意时刻或两级台阶通过。
* [禁用地形查询与导出对照](../results/manual_policy.json) 12 项通过。两套网络都覆盖 22 个阶段，PyTorch 与 ONNX 最大绝对误差均小于 10⁻⁶。[接地观察器](../results/manual_support_v4.json) 26 组检测 38 次真实着地，无提前确认。主键盘、小键盘、失焦、失能和场景切换由隐藏窗口测试。

## 复现

从 06 根目录进入 rl/end_to_end。已有初态库和归一化参考无需重建。训练使用新标签，默认模型不会自动替换。

```powershell
$py='D:/StackForce/SimReady/training-data/environments/mjlab-1.6.0-cuda/Scripts/python.exe'
Set-Location rl/end_to_end
& $py -B check_manual_replay.py --nearby 72 --tag local_v4
& $py -B check_manual_replay.py --offset 72 --nearby 30 --broad-yaw --tag local_heading
& $py -B check_blind_step.py --tag local_v4
& $py -B check_manual_routes.py --n 3 --tag local_v4
& $py -B check_manual_routes.py --extra --n 2 --tag local_extra
& $py -B check_manual_routes.py --sweep --n 1 --seed 62508 --tag local_sweep
& $py -B check_manual_policy.py
& $py -B check_manual_support.py --active --controller manual_live:ManualLive --tag local
& $py -B explore.py --rmuc --smoke
& $py -B train_landing.py --tag repeat_landing04 --iters 100 --n 384
& $py -B fit_landing_push.py --model runs/repeat_landing04/step_100.onnx --tag repeat_push
& $py -B fit_touchdown.py --n 52 --tag repeat_grid
```

训练库由 bank_incline.py 与 landing_feedback.py 生成。实时策略不加载存档的关节初态。check_manual_replay.py 加 `--landing off` 可做原地对照，指定 `--landing runs/标签/step_100.onnx` 仅测试对应网络，不叠加当前校准。默认不指定参数时使用完整清单。旧版手动跳跃文件与原清单保存在 [切换前副本](../results/before_landing04)。`--legacy-jump` 对应更早的测距对照，日常使用保持默认入口。
