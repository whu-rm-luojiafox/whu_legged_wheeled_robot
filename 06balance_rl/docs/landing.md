# 自由驾驶、落地碰撞与拒跳制动

[打开 06 赛场](../open_rmuc2027.cmd)　[长期基准](../PROJECT_BASELINE.md)　[旧版本测试](rolling_steps.md)

## 结论与操作

当前是带场地测量辅助的 MuJoCo 仿真。独立技能在本地窗口中使用动作先验、PPO 残差和反馈控制。自由驾驶仍有失败样本。没有训练新权重，未接入实车。

* 重新打开标题带 Local terrain 的窗口。W 直行，点按 7 授权一次，按住 7 至第二跳发力，松开取消尚未提交的第二跳。提前松 W 仍会取消排队。短台面进入收腿或起跳后松 W 请求制动，持续按 W 仍可能驶出台面。
* F 和 T 在同一赛场。离开 T 起点后可执行平地和单级跳跃。9 的训练箱可从前、后、侧方正对立面接近。屏幕的 STEP、ROAD、PAIR、DROP、WALL 和 BLOCKED 描述当前前方形状。
* 看到 BRAKING 后松开 W，停稳再重新按。R 可打断并失能。BODY LOAD STOP 表示碰撞后持续承重，需先检查。没有按 7 时，普通接近不自动减速。高速到约 0.5 m 才要求跳跃，现有制动无法保证避碰。
* 只有短距、近乎正对、腿长约 22 cm、符合加速姿态的两级台阶通过了专用连跳验证。第一层进深约 80 cm，第二立面高 15 cm，带凸缘。自由平地连跳和连续上两级分开验收。向下 20 cm 的动作仍是实验，默认拒跳并制动。

## 根据四次操作记录排查

![原始按键与重建轨迹](../results/landing_replay.png)

[17:47 原始轨迹](../results/jump_1747.json)中，F 场蓝公路斜向接近，按键帧实速 1.76 m/s，松 W 后上台，车头持续承重。最大倾角 28.61°，记录结束时 19.04°。旧版的蓝方网格在轮胎着地时产生了接近水平方向的异常法向，青色曲线采用修正后的几何与控制。[旧版重建](../results/probe_nose_legacy.json)末态 18.82°，[新版重建](../results/probe_nose_current.json)末态约 0.39°，无机身触地。通过按键和位置反推初始姿态及腿长，无法精确恢复所有求解器状态。瞬时仿真接触力不可作为真实零件受力。

[17:49 日志](../results/jump_1749.json)中，车已由 T 开到蓝方公路上层，按 7 时朝向落差。旧版仍要求对准中心台阶，继续往前行驶并磕地。新版识别为 DROP 并制动。另存的[试验下跳](../results/probe_drop_check.json)仍有失败，未启用。

[17:51](../results/jump_1751.json)和[17:52](../results/jump_1752.json)均从训练箱背面接近。旧距离沿固定世界 X 轴计算，变成 −6.35、−6.17 m，按键被拒。[按原按键时序重建](../results/return_runs.json)时轮缘到实际立面分别约 2.23、2.06 m，两次均腾空、上台并落稳，按键帧位置相差约 2 mm 或更少。只调整起始条件，运动过程中未传送或改写速度。

## 本轮验证

| 检查 | 结果 | 统计口径 |
|---|---:|---|
| 蓝公路配对试验 | [旧版 0/12](../results/probe_nose_batch_legacy.json) → [只补蓝方台面 5/12](../results/probe_nose_batch_slab_only.json) → [再延长直道平面 9/12](../results/probe_nose_batch_geometry.json) → [合并 12/12](../results/probe_nose_batch_current.json) | 起点、偏角、腿长、摩擦、弹簧和落地转向配对。仅修几何仍可能驶出短台面 |
| [常规行进上阶](../results/rolling_steps.json) | 56/56 | 0、8、9、J、F 正向已测条件 |
| [自由行驶开发组](../results/free_routes_active.json)与[追加回归](../results/free_routes_holdout.json) | 40/40 和 80/80 | 这两批参与定位和调整，保留[落地刹车过强的失败样本](../results/free_routes_before_landing_trim.json) |
| [冻结参数后的新样本](../results/free_routes_independent.json) | 59/60 | 9 反向与侧向 24/24，F 平地单跳 12/12，9 与 T 离开原入口后的移动平地连跳 23/24。均无非轮触地。第 102 号 T 在 2.24 s 松键前未满足再次发力条件 |
| 加速上阶参数检验 | [47/48](../results/probe_ramp_live_6031.json)、[96/96](../results/probe_ramp_live_764801.json)、[55/55](../results/probe_ramp_live_63781.json) | 另有首批 16 个固定用例未计入。199 次扰动中 1 次车头触地，峰值 28.49°。保留种子 6031、第 30 例。这些分组参与反馈参数选择 |
| [拒跳后停车](../results/check_refusal.json) | 12/12 留足距离停稳，4/4 失能中断 | F、9、J 距离约 1.43 至 1.55 m，T 起步加速中约 0.93 m。另测 0.50 至 0.53 m 的 8 次均碰撞，零次算成功 |
| [蓝公路下沿拒跳](../results/probe_drop_live.json) | 28/28 停稳 | 轮缘最小余量约 3.2 cm。按键后持续按 W，测试结束前解除前进锁 |
| [按键与连跳](../results/jump_button.json) | 126/127 | 包含静止、加速、平地和两级，种子 6313 的两级样本拒跳 |

各组条件有重合，不能合并为全场成功率。自由行驶脚本使用起始姿态和按键注入，不测试操作系统的物理键盘。窗口另通过鼠标、使能、台阶和赛场跳跃冒烟测试。

## 实现与后续训练

[地形识别](../rl/end_to_end/jump_terrain.py)沿两轮与中间三条路径测量高度差、进深、偏斜和坡度，训练箱使用射线与实体盒相交。[实时控制](../rl/end_to_end/live_control.py)按地形和状态选择动作，[加速反馈](../rl/end_to_end/ramp_feedback.py)限定在水平 20 cm 台阶的特定姿态，调整前 100 ms 轮速目标。越障后重新接管时保留行驶方向，限制落地初段附加制动。普通二跳允许 20 ms 连续承重，或最近 60 ms 至少 39/48 子步双轮承重且当前连续至少两个子步承重。两级专用动作另有首次落地、承重和姿态门槛。

[场地](../simulation/rmuc2027/field.py)按 CAD 补齐蓝公路坡面并扩展直道的平面接触区。[几何复核](../simulation/rmuc2027/verify_centre.py)核对中心 99,700、直道和接缝 16,652、红蓝公路 21,128 条射线，采样最大高度差 1.0006 mm。场地和接触真值仅参与仿真监督与评分，无板端测距实现。

[现有训练](../rl/end_to_end/train_step.py)已惩罚机身触地、受力时间、触阶和倾角。交还 DRIVE 后只额外跟踪 24 帧即 0.48 s，保持直行速度，无法充分覆盖短台面停车、落地转向和较晚磕碰。下一轮训练应加入这些工况、不同释放时机及连续跳跃，延长验收至制动完成，单列所有非轮接触。MJLab、非对称 PPO、历史估计、独立技能、域随机化、气弹簧与 24 V 限幅保留。

## 复现与回退

从 rl/end_to_end 使用 README 的 Python 环境运行。早期版本源文件在 [pre_landing_backup](../results/pre_landing_backup/)；归档仅用于离线对照。回退时将其中 field.py 和 verify_centre.py 恢复到 simulation/rmuc2027，其余 Python 文件恢复到 rl/end_to_end。04、05 和固件未修改。

```powershell
& $py -B probe_nose_batch.py --legacy
& $py -B probe_nose_batch.py --old-controller
& $py -B probe_nose_batch.py
& $py -B probe_nose.py --detail --tag current
& $py -B plot_landing.py
& $py -B check_returns.py
& $py -B check_free_routes.py --start 96 --n 12 --tag independent
& $py -B probe_ramp.py --seed 6031 --n 48
& $py -B probe_ramp.py --seed 764801 --n 96 --fixed 0
& $py -B probe_ramp.py --seed 63781 --n 55 --fixed 0
& $py -B probe_drop.py --live
& $py -B check_refusal.py
& $py -B check_double.py
& $py -B check_jump_button.py
& $py -B ../../simulation/rmuc2027/verify_centre.py
& $py -B explore.py --rmuc --smoke
```
