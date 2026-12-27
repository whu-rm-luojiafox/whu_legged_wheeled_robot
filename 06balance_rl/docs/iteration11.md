# V11 平衡与技能交接

本版限 MuJoCo 仿真。沿用 V10 的八只被动导轮、气弹簧、24 V 电机模型和控制接口，没有更新 F407 推理或连接 CAN。固件和仿真的能力分开验收。

## 从干净检出启动

在 06balance_rl 目录运行。原生预览使用 Python 3.12、MuJoCo 3.11、NumPy、ONNX Runtime、GLFW、Pillow 和 SciPy。Windows 启动器优先使用项目本机 MJLab 环境，找不到时使用 PATH 中的 Python。首次检出可先试平地和 20 cm 单级。

```powershell
python -m pip install mujoco==3.11.0 numpy onnxruntime==1.23.2 glfw pillow scipy
python -B -X utf8 rl/end_to_end/explore11.py --course 9
```

原始 CAD、私有渲染网格、场地图包和个人操作回放保留在本机。缺少 light_visuals.zip 时使用碰撞体显示车身。赛场、二级 T 和跨地图的 --smoke 需要先构建 RMUC 资源。遵循[场地来源说明](../simulation/rmuc2027/NOTICE.md)，[构建工具](../simulation/rmuc2027/build_field.py)会下载并校验固定版本的资源包。

```powershell
python -m pip install requests embreex fast-simplification
python -B simulation/rmuc2027/build_field.py
python -B -X utf8 rl/end_to_end/explore11.py --course F
```

- [小阶](../open_simulation_v11.cmd)按住 W，X/C 连续升降，Z 恢复默认腿长，B 切视角。Tab 菜单选择 V10 对照会重开当前场景。
- [20 cm 单级](../open_v11_20cm.cmd)可按着 W 再按 F。授权立即生效。遇阻后依据轮速变化、IMU 和当前驾驶参考触发收腿，仍需有足够的升腿和行驶时间。松 W 或再按 F 取消。首级交接后最多保留 480 ms 接续一次，稳定连续 8 帧后缓降至 22 cm。取消、失衡保护和 R 重启均清除攀爬的高腿目标。
- 7 点按单跳、长按请求接续、松开取消后续跳跃。起跳时机由人判断。检测触地与恢复平衡分别计时，姿态保护中取消连跳并退出已触地的落地控制。传感器异常及严重倾翻保留锁定。R 失能，静止后再按 R 尝试起立，空格可中止自救。
- [赛场](../open_v11_rmuc.cmd)使用默认策略。[二级试验入口](../open_v11_stairs_trial.cmd)仅用于比较 B 残差，仍需 W 和 F，存在单级误触二次动作和碰撞风险。默认不开启。未向策略提供场地坐标、台阶距离、导轮接触标签或接触力。

## 定向修复和验证

控制周期 20 ms，每周期 16 个物理子步。静跳保持进入落地阶段时的轮位参考，后仰明显时由独立反馈策略修正落地动作。后折腿起立使用单独校准的末段目标，在无指令且稳定后只锁存一次停车参考。单侧导轮支撑时，根据姿态、编码器和静稳程度尝试一次卸载。原倾角阈值和连续静稳解锁仍有效。

| 回放项目 | V10 | V11 |
|---|---:|---:|
| 19 cm 静跳，8 秒内沿起始前向的最大后退 | 2.789 m | 0.067 m |
| 同一次跳跃最大倾角 | 22.22° | 11.52° |
| 同一次跳跃落地轮位参考极差 | 26.66 rad | 0 rad |
| 两次后折腿 R 重启，末段站稳且无非主轮接触 | 0/2 | 2/2 |
| 两次单侧导轮支撑，4 秒内恢复 | 0/2 | 2/2 |
| 17–34 cm 的 12 档静跳，气弹簧 97 和 103 N | 24/24 | 24/24 |
| 上述 24 次最大后退 | 1.482 m | 0.091 m |
| 20 cm 原生场景 8 个 F 按键时刻，过台后停车受控 | 5/8 | 7/8 |

[逐例落地及起立数据](../results/landing11_final.json) · [完整入口 F 扫描](../results/nativeF11_final.json) · [导轮恢复及中断](../results/recover11_peak.json) · [镜像与航向扰动](../results/recover11_stress_e.json)

19 cm 回放只保留一次 7，V11 第 0.52 秒检测触地，0.88 秒交还行驶。两次侧撑在 2.62、2.20 秒解除锁定。前倾快照、后倾邻帧、静跳和 R 重启记录参与训练或选参，以上为回归检查，不能外推比赛通过率。高速倒退的相邻快照仍有一次在 4 秒内未解锁。R 重启统计从交接到行驶开始，起身过程中的原有支撑不计入该项。

## 训练取舍与长期目标

[行驶 A](../runs/terrain11_balance_a/assessment.json)和[行驶 B](../runs/terrain11_balance_b/assessment.json)均从 G60 续训，保留 MJLab、PPO、非对称 Actor-Critic、历史状态和域随机化。以当前及预测倾角连续调整奖励，风险高时腿长项仅保留 10%，前向速度项保留 25%。B 增加侧端停车与低速回交 H5。共 1,048,576 个环境步，两次训练器计时合计 343.39 秒。Warp 发出圆柱接触数量、EPA 容量警告，B 记录到 5 个数值异常步。以下采用原生 MuJoCo 复测，分母来自不同测试组。

| 项目 | 目标 | 当前证据 |
|---|---:|---|
| 平地行驶 | ≥99% | G60 与两候选均 4/4，样本不足 |
| 5 cm 自适应 | ≥95% | 正向严格通过 G60 3/16，A 5/16，B 4/16 |
| 6 cm 自适应 | ≥90% | 三者均 1/12 |
| 10 cm 越障 | ≥85% | 本次未独立复测 |
| 20 cm 主动跳跃 | ≥90% | 7 的触发时间扫描 9/20，和 V10 同档 |
| 20 cm 借力攀爬 | ≥85% | F 模块随机单级 12/12 受控并降腿，均有导轮承力，严格通过 0/12 |
| 二级台阶 | ≥80% | F 默认合成双级 0/12，T 场地 1/12 受控。7 双跳时机扫描 2/13 |
| 高处落地恢复 | ≥95% | 20 cm 下落 G60 3/8，A 5/8，B 3/8 |
| 多姿态倒地自救 | 待定 | 五个内置姿态最终均在 DRIVE，非随机总体成功率 |

[行驶对照 A](../results/balance11_a.json) · [行驶对照 B](../results/balance11_b.json) · [按键及跳跃回归](../results/skills11_final.json) · [攀爬实验与判据](../rl/end_to_end/CLIMB11.md)

行驶继续采用 G60。两组侧端共 20 次试验，B 与 G60 的稳定停车均为 11/20，B 触发保护由 7 次增至 9 次。两者严格无接触均 0/20。F 默认使用原攀爬网络与新授权及交接逻辑。单级导轮仿真峰值约从 3.17 kN 升至 4.35 kN，缺少实物载荷许可。短间距攀爬残差经过 3 轮 CEM 共 2915 次后缀评估，B、C 在合成双级分别 5/12、6/12 受控，迁移到 T 均 0/12，保留实验状态。落地和侧撑恢复采用独立的小型闭环残差与原生仿真 CEM 搜索，不计入 PPO 步数。

## 复测

在 rl/end_to_end 下运行以下命令，选择尚未使用的 tag。前两项需要构建赛场。训练依赖和更早版本见项目 README，行驶训练指令见上方两份 assessment。个人回放相关的训练和审计另需本机 results/preview10 记录。仓库只提供选定的参数、模型和汇总数据，历史版本的中间检查点及旧实验报告不全。

```powershell
python -B audit_skills11.py --tag replay
python -B audit_f11.py --tag replay
python -B check_climb11.py
python -B check_transition11.py
```