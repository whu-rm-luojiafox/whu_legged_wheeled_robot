# V6.1 小阶与落地交接实验

[独立入口](../open_simulation_v61.cmd) · [权重清单](../rl/drive61.json) · [V6 基线](iteration6.md) · [控制逻辑](../rl/end_to_end/drive6_runtime.py)

**结论。** 选用 B 第 80 次更新加本体观测切换逻辑，暂留仿真。沿用原奖励继续训练只带来很小的收益。小阶的主要改进来自减少短时卸载引发的下落接管，以及更重视持续支撑的奖励。中央二级台阶、磕地后的自救仍需单独优化。

## 体验与回退

默认 Y。按住 W 直接驶过四级 2.5 cm，U 为五级 3 cm，L 为 4 cm 单级，F 为自由赛场，T 为中央二级台阶。M 在 V6.1 和原 V6 之间切换并用相同种子重开，重开后重新按 W。N 换种子。单按 7 请求一次，长按允许落地后再跳，松开撤销后续请求。B 第一人称。日志分开写到 results/preview61。

TILT LOCK 时普通方向输入被拒绝。在仿真里松开方向键，按 R 失能，停稳后再按 R 重新使能。若已 OFF，只需停稳后按一次 R。若 DRIVE 下仍有机身承力，界面会提示检查车身与支撑。旧 [V6 入口](../open_simulation_v6.cmd) 仍可对照 H5。默认 V5、04 和 05 的配置及板端固件未切换。

## 续训与原因对照

三组都从 E120 加载 Actor 和 Critic，均重新建立优化器、使用同一随机种子 61227、320 个并行环境、32 拍、80 次更新，各 819,200 控制步。A 102.32 s，B 99.64 s，C 99.58 s，不含初始化与评估。B 第 19 次有一个物理样本触发异常隔离，被按失败回合重置。其余两组该计数为零。单种子短程实验不足以判定方法的一般优劣。

* [A 原奖励](../runs/rough61_a/metrics.jsonl) 允许到达末级后一帧稳定即计奖，之前碰过机身也有部分通过奖。
* [B 新奖励](../runs/rough61_b/metrics.jsonl) 保持 A 采样，要求越过末级后连续四拍双轮稳定、无历史机身触碰才计完整通过奖。增加前倾趋势、冲量、弹跳与打滑惩罚。碰撞后重新站稳仍有恢复奖励。接触与地形只用于训练和独立评估。
* [C 新课程](../runs/rough61_c/metrics.jsonl) 在 B 的基础上提高 22 cm 直入和五级 3 cm 的抽样量，替换原来四级 2.5 cm 训练道。主组降至 75/107，未选用。

[36 例对照](../rl/end_to_end/check_rough61.py) 固定 22 cm 正入，只按 W。每种权重分别使用原切换和加入碰坎识别的切换，无跳跃，因此不受跳跃尾段改动影响。

| 训练 | 原切换通过 | 新切换通过 | 新切换有机身接触 | 新切换触发保护 |
|---|---:|---:|---:|---:|
| [V6](../results/rough61_v6.json) | 24 | [27](../results/rough61_ibase.json) | 6 | 1 |
| [A](../results/rough61_a.json) | 25 | [28](../results/rough61_ia.json) | 6 | 4 |
| [B](../results/rough61_b.json) | 26 | [29](../results/rough61_ifinal.json) | 5 | 1 |
| [C](../results/rough61_c.json) | 25 | [27](../results/rough61_ic.json) | 5 | 1 |

V6 中 35/36 触发过下落补偿，最终候选为 10/36。不能把全部触发都判作误触。旧版同时切走行驶网络，短暂卸载时可能错过轮腿恢复。新逻辑要求 IMU 向上冲击同时伴随俯仰角速度或轮速落差，短时间内对卸载多做确认，连续卸载至第六拍仍交给下落恢复。普通下落保留原时序。检测阈值为仿真工程值，未做实车 IMU 标定。

## 未参与选型的验证

[额外种子 861500 至 861509](../results/holdout61.json) 固定 22 cm，改变初始角度、起步时间、距离、摩擦、气弹簧和 Shift。按原生 MuJoCo 每个 1.25 ms 子步计非轮接触。通过要求前进越界、无机身承力、无保护、末段姿态与跟速达标、末 300 ms 双轮承重占比至少 80%。以下为配对工况次数。

| 场景 | V6 | V6.1 |
|---|---:|---:|
| 2.5、3、3.5 cm 单级 | 30/30 | 30/30 |
| 4 cm 单级 | 1/10 | 5/10 |
| 四级 2.5 cm | 8/10 | 10/10 |
| 五级 3 cm | 0/10 | 8/10 |
| 上阶 60 例发生非轮接触 | 18 | 3 |
| 上阶 60 例触发保护 | 13 | 1 |
| 10、20 cm 驶下 | 16/20 | 16/20 |

[短平台](../results/shelf61.json) 先上 2.5 cm 后下 12.5 cm，台面长 20、30、45、60 cm，各 5 个种子。V6 为 7/20，V6.1 为 19/20，仍有一例承重和偏航不达标。[实际预览入口](../results/preview6_5689b0cd2059.json) 的 U 从 0/8 到 5/8，L 从 0/8 到 2/8。[只改腿长](../results/height6_5689b0cd2059.json) 时，L 在 22 cm 为 0/5，26 cm 为 5/5。默认腿长仍为 22 cm。

## 首次磕地与自救

从[原始现场](../results/incident61_F.json) 取按键前的完整状态恢复，按原时钟输入到首次 R 之前。[原版重放](../results/incident61_replay.json) 的位置与原记录最大差约 0.05 mm。10.98 s 按 7，11.40 s 估计落地，11.54 s 开始落地控制，11.74 s 车头承力，11.80 s 保护，12.36 s 方向输入被拒绝。原始日志中 12.90 s 失能，13.46 s 再使能，14.58 s 已回 DRIVE。

V6.1 对低速加速型跳跃，在已估计起跳及落地、姿态变化较快时提前结束起跳参考段。保留原有稳定确认、连续跳判据和保护。最初的试验在一个单轮反转偏移样本中造成 137.9° 翻倒，最终增加轮子反转、左右轮速失配和偏航过快的否决条件。该例恢复成原有轨迹，仍会磕碰。原现场的落地接管提前至 11.42 s，最大倾角 23.2° 降至 6.8°，非轮接触峰值从 5401.7 N 降至 0，11.96 s 恢复 DRIVE。峰值为仿真估计。该轨迹用于调试，不能当作独立验证。

[原版邻域](../results/landing61_cfeffe170036.json) 与 [V6.1 邻域](../results/landing61_5689b0cd2059.json) 含原现场和 14 个起点平移样本，完整通过 0/15 → 7/15，机身接触 15/15 → 7/15。起点后移 3 至 6 cm 的 6 例全部失败。

[复使能 V6](../results/rearm61_v6.json) 与 [V6.1](../results/rearm61_ifinal.json) 按固定时钟释放 W、R 失能 0.56 s、再 R，观察 6 s。20 例包括未跌倒对照。末段稳定 16 → 17，之前磕地 18 → 6。三例失败均在 U。新旧版进入恢复时的物理状态不同，不能据此宣称自救网络变强。没有改自救网络或放宽保护。

## 其余回归和部署

* [主组](../results/drive6_t61final_full.json) 72/107 → 80/107，平地保持 27/27，驶下保持 29/30。6、10 cm 直接驶入仍共 0/20。[细分组](../results/micro6_t61final_full.json) 71/80 → 77/80。
* [固定时钟 T 两跳](../results/chain61_timing.json) 原 H5、V6、V6.1 分别通过 14、13、14 组，共用 28 组工况。没有证据表明二级台阶已经普遍改善。[单跳盲测](../results/blind6_t61final.json) 46/48，20 cm 两次失败，接触前六路指令与平地最大差为零。[交接回归](../results/handoff6_t61final.json) 12/12。
* [X-CUBE-AI 主机验证](../results/st61_final/validate/network_validate_report.txt) 128 帧含 64 帧修正激活。C 输出对 Torch 最大绝对差 7.63×10⁻⁶。单图 34,137 MACC、权重 113,004 B、激活 848 B。切换逻辑在 Python 控制器，单独 ONNX 不含模式管理。没有更新固件、接入 CAN 或验证板端时限。

## 复现

在 rl/end_to_end 中使用现有 MJLab Python。用新标签保留原始记录。训练 A 去掉 --clean-landing，C 另加 --stairs。候选标记工具只写模型元数据。评估及重放脚本见 [独立种子](../rl/end_to_end/holdout61.py)、[现场](../rl/end_to_end/check_incident61.py)、[二级](../rl/end_to_end/check_chain61.py)。

```powershell
$py = 'D:/StackForce/SimReady/training-data/environments/mjlab-1.6.0-cuda/Scripts/python.exe'
& $py -B train_drive6.py --tag replay61_b --n 320 --iters 80 --save 40 --focus --std .18 --lr .00035 --curriculum 1 --seed 61227 --init runs/rough6_e/checkpoint_120.pt --clean-landing
& $py -B route61.py runs/replay61_b/drive_80.onnx runs/replay61_b/trial.onnx
& $py -B check_rough61.py --model runs/replay61_b/trial.onnx --tag replay61
& $py -B check_rearm61.py --model runs/replay61_b/trial.onnx --tag replay61
```
