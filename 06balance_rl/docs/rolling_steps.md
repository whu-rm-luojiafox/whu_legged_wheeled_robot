# 带速跳阶与车尾触地回归

此页保留 Rolling steps 版本的测量。Local terrain 版本已更改拒跳制动、判定路线和落地保护，见[新复测](landing.md)。

[仿真按键表](../README.md)　[中心台阶](double.md)　[失能反弹和接触模型](contact_and_jump.md)

## 复现和判断

仿真旧版有两种外观看起来类似的故障。第一种在起跳前就拒绝了按键。J 和 F 红公路在距立面约 1 m 时仍要求普通预压的距离，T 又只有一个 20 ms 的触发周期。单级入口在同一个控制周期松 W 和按 7 也可能先取消再拒跳。第二种发生在起跳后。平地按 W 和 Shift 行驶 3 s，松 Shift 后 80 ms 按 7，车体仍在俯仰过渡中。按旧时机起跳，车尾可落到地上并持续支撑，倾角约 24°。这证明控制器有失败工况，截图本身不能确定触发顺序。

![平地换挡和 20 cm 台阶的独立仿真轨迹](../results/rolling_step.png)

[车尾姿态 CSV](../results/rolling_tail.csv)　[20 cm 台阶 CSV](../results/rolling_step.csv)。左图在同一版本仅绕开换挡保护和尾撑回正，右图为正常 9 场景键盘试验。阶面阴影从轮轴越过立面的采样时刻开始。所有实测均来自原生 MuJoCo。

## 使用范围

* 保持默认 22 cm 腿长，直行按 W 接近。0、8、9 分别为 6、10、20 cm 台阶。J 和 F 红公路也支持近距快跳。第一次可在轮缘距立面约 0.9 至 1 m 时点按 7，保持 W 至开始跳跃，短台面上随后松 W 制动。即使点按，极早的请求仍需等到物理起跳区间。普通和加速档的快速动作目标分别约为 68、75 cm。
* T 和 F 中心正面从短距起步。建议在轮缘余约 0.8 至 1 m 时按 7。点按停一级，按住至 Hop 2 请求第二跳。已验证的发力时刻为速度参考约 1.83 或 1.86 m/s，实速约 1.42 或 1.45 m/s。后一个周期要求间距 53 至 63 cm、低横滚角速度和合适的轮速，前 9 帧按速度差修正两侧轮速。过近时仍拒跳。
* F 默认出生点直行会接近斜切高墙，局部高差约 36 至 40 cm。窗口的 Wall over 28 cm 表示扫描检测到过高立面。请松 W 并改道，或按 T 到中心入口。保护拒跳不等于车辆主动刹停。
* W 松开时仅在已达到验证过的起跳窗口才接收为落地制动。9 匀速快跳允许松 W 后至多 40 ms 内在匹配的轮速、姿态和距离下起跳。普通预压只在已匹配的位置接管。提前松开 W 仍取消排队。松开 7 撤销尚未开始的第二跳。
* 处于换挡过渡时保留直行请求，等待姿态稳定。若已出现持续车尾支撑，需满足低轮速、陀螺仪、关节位置等检查，才在仿真中执行一次受限的收腿回正。每次使能最多尝试一次，恢复不计入跳阶成功。R 失能优先。

## 验证数据

| 验证路径 | 结果 | 说明 |
|---|---:|---|
| [0、8、9、J、F 红公路](../results/rolling_steps.json) | 56/56 | 按键实速 1.98 至 2.21 m/s，含松 W 与按 7 顺序互换。均有腾空、落稳且无非轮触地 |
| [J 和 F 近距](../results/field_motion_live_trim.json)及[追加高速组](../results/field_motion_live_alternate.json) | 56/56 和 24/24 | 200 至 480 ms 离地，峰值倾角小于 10° |
| [T 和 F 中心入口](../results/centre_window_integrated.json) | 32/32 | 第 61、62 周期，同帧按键顺序互换，含单、双跳 |
| [后一个周期的边界样本](../results/centre_window_integrated_holdout.json) | 96/144 | 44 例距离不足，4 例横滚门槛拒跳。拒跳只观测至拒绝时刻，未统计为安全落地 |
| [中心随机连跳](../results/rolling_centre_fresh.json) | 65/72 | 7 例保护拒跳，已发起的样本无机身触地。该样本沿用上次独立检查的随机种子 |
| [换挡与车尾支撑](../results/coast_tail_live.json) | 26/26、11/11 | 新逻辑 26 组无机身接触。绕过换挡保护的 16 组中 11 组进入尾撑回正，最大平移约 11 cm |

场地识别、触发与落地反馈均在控制监督层。训练基准、已选 PPO 权重、24 V 力矩约束、控制周期和气弹簧保持原样。没有执行实车控制。对中心两级从后方斜坡以 2.0 或 2.2 m/s 匀速直接冲入的额外 CEM 候选仅 [1/6](../results/centre_cruise_candidate.json) 通过，已排除。该入口仍会拒绝不匹配的高速请求，不能用单阶的通过率替代。

## 重现

重开模拟器，标题包含 Rolling steps。窗口只在本机保存最近一次跳跃和机身触地的短记录，分别位于 results/last_jump.json 和 results/last_contact.json。记录仿真模式键、姿态、速度、轮底高度、当前承重和峰值接触，场景切换或关窗时也会写出。下一次同类记录会覆盖上一次。

从 rl/end_to_end 运行下列命令，Python 环境见 README。脚本以 --live、integrated 和 active 标识通过实际键盘控制逻辑的测试。旧时机和绕开门槛的试验仅供诊断。

```powershell
& $py check_rolling_steps.py
& $py probe_field_motion.py --n 14 --live --fresh --tag _trim
& $py probe_field_motion.py --n 12 --live --alternate --shift-only --tag _alternate
& $py probe_centre_window.py --batch integrated
& $py probe_centre_window.py --batch integrated_holdout
& $py tail_support.py
& $py plot_moving_step.py
& $py fit_centre_cruise.py --check
& $py explore.py --rmuc --smoke
```
