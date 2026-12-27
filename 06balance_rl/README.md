# 06 串联腿底盘

[V9 已确认的九项操作与训练需求](PROJECT_BASELINE.md#v9-操作与训练需求) · 继续执行下列通过率目标。

## [V8 仿真验收目标](PROJECT_BASELINE.md#v8-仿真验收目标)

下表记录项目目标，实测数据单列在各轮训练报告中。修改时与开发基准同步。

| 项目 | 目标通过率 |
|---|---:|
| 平地正常行驶 | ≥99% |
| 5 cm 自适应通过 | ≥95% |
| 6 cm 自适应通过 | ≥90% |
| 10 cm 越障 | ≥85% |
| 20 cm 主动跳跃 | ≥90% |
| 20 cm 借力攀爬 | ≥85% |
| 二级台阶 | ≥80% |
| 高处落地恢复 | ≥95% |
| 多姿态倒地自救 | 待定 |

## 仿真入口与版本记录

**V11 平衡与交接仿真**　[5 cm 小阶](open_simulation_v11.cmd) · [20 cm 台阶](open_v11_20cm.cmd) · [RMUC 赛场](open_v11_rmuc.cmd) · [独立双级实验](open_v11_stairs_trial.cmd) · [安装、训练与验证](docs/iteration11.md)

- W 行驶中按 F 即可授权，保持 W 接近，松 W 或再按 F 取消。点按 7 请求一次跳跃，长按允许接续。重启和攀爬结束回到 22 cm 目标。Tab 可切回 V10 对照。
- 仅供 MuJoCo 仿真。双级仍未达标，导轮承载未经实物确认。新行驶 PPO 暂不替换 G60。旧版和板端代码不随仿真入口切换。

**V10 八导轮仿真**　[5 cm 小阶](open_simulation_v10.cmd) · [20 cm 台阶](open_v10_20cm.cmd) · [RMUC 赛场](open_v10_rmuc.cmd) · [几何核对图](results/geometry10_check.png) · [训练及完整对照](docs/iteration10.md)

- 试小阶直接按住 W，7 手动跳，F 授权借力攀爬。按 Tab 在同一个八导轮模型上切换 V9 和 V10 行驶权重。保留原默认入口。
- 两组随机进场中，5 cm 严格合格 20/64，6 cm 为 1/24。F 攀爬恢复控车 32/32，全部发生导轮承力，尚未确认实物承载能力。低腿长、二级台阶和侧翻仍是主要失败场景。仅供仿真。

**V9 联合仿真实验**　[5 cm 小阶](open_simulation_v9.cmd) · [20 cm 台阶](open_v9_20cm.cmd) · [RMUC 赛场](open_v9_rmuc.cmd) · [训练、失败记录与复测方法](docs/iteration9.md)

- 5–6 cm 直接按住 W。点按 7 发出单跳请求，长按允许接续，松开取消后续请求。F 授权借力攀爬，等升腿并稳定后按住 W，轻点 A/D 可修方向。准备时再按 F 取消，攀爬后可用 Z 恢复默认腿长。
- 趴地时松开行驶键，等车身安静后尝试自主恢复。严重过倾保留保护，R 失能，静止后再按 R 尝试自救。X/C 连续升降，B 切视角，Tab 选场景或切换行驶对照。
- 首轮 5 cm 完整通过 8/32，6 cm 为 0/12。20 cm 借力攀爬恢复行驶 18/32，全部发生未经确认的非轮承力，合格 0/32。此版仅供仿真，原默认入口和固件保持不变。

**V8 独立仿真实验**

- [20 cm 借力攀爬 A](open_perch8.cmd)　按 **F**（D 右边）或点左下角「升腿攀爬」。等约 3 秒，看到「已升腿」后按住 W。准备期间再按 F 可取消并恢复先前目标腿长。
- [5 cm 行驶 B20](open_terrain8.cmd)　直接按住 W，不含攀爬技能。
- 两个入口都支持按住 X 升腿、C 降腿，7 跳跃，R 使能或失能。按 Tab 或点「選單」重开、换场地或切换对照版本。原场景快捷键已移除。

[训练与验收报告](docs/iteration8.md)　B20 新组 5 cm 完整通过 15/64，22 cm 腿长仍为 0/8。攀爬恢复行驶 11/20，全部发生机身承力，详见[接触与限制](docs/perch8.md)。均未达标，默认入口与固件保持不变。

[需求复核、实车参考和分阶段训练建议](docs/requirements72.md)　[直接测试 5 cm 单阶](open_curb_5cm.cmd)。使用 V7.1，W 直行，M 同种子切换 V7，等号键重开 5 cm。当前 24 组测试仅 2 组无磕碰稳定通过，实验候选没有替换原策略。

**V7.1 接触响应仿真候选**　[启动 V7.1](open_simulation_v71.cmd) 默认进入 F。按 L 试 4 cm 单阶，按住 W，M 同种子切换 V7。按 9 试 20 cm 直壁，仍由驾驶员按 7 起跳。若已撞墙且提示 Hard impact，松 W 或用 S 后退。独立测试中 4 cm 无磕碰稳定通过由 7/12 提高到 10/12，6 cm 及以上仍未达到无跳跃通过要求，部分坡面冲击更大。原默认入口和固件不变。[对照、训练与失败记录](docs/iteration71.md)。

**V7 仿真候选**　[启动 V7](open_simulation_v7.cmd) 进入 F。M 同种子切换 V6.2，B 第一人称。1 平地，9 单级 20 cm，T 中央二级台阶。W 前进，长按 X / C 调腿高，点按 7 单跳，长按 7 允许接续，松开撤销后续请求。按键由驾驶员决定，首跳支持变化的腿长。长腿收腿需要时间，二级台阶和深翻自救仍不可靠。保留原默认入口和板端配置。[训练、回放与失败记录](docs/iteration7.md)。

**V6.2 仿真候选**　[启动 V6.2](open_simulation_v62.cmd) 进入 F，M 同种子切换 V6.1，B 第一人称。W 行驶，点按 7 单跳，长按连续请求。按斜杠再按住 W 可测试无跳跃的 30 cm 下落。新增落地残差、延迟着地缓冲和两类自救动作。T 二级台阶仍为 14/28，保留原默认入口与板端配置。见 [实测、失败场景与使用说明](docs/iteration62.md)。

**V6.1 仿真候选**　[启动 V6.1](open_simulation_v61.cmd)，M 在 V6.1 和原 V6 之间同种子重开。Y 和 U 分别试四级 2.5 cm、五级 3 cm，F 自由驾驶，T 中央二级台阶。默认入口、V6 启动器和实车工程保持原配置。见 [续训对照、现场复现和失败记录](docs/iteration61.md)。

**V6 仿真候选**　[双击独立入口](open_simulation_v6.cmd) 进入连续四级 2.5 cm。按住 W 行驶，M 用相同种子重开并切换 H5 对照。P 是 3 cm 单阶，L 是 4 cm 单阶，U 是连续五级 3 cm。L 和 U 仍容易碰车身。见 [训练、实测与适用范围](docs/iteration6.md)。默认入口和板端工程继续使用原配置。

先读 [长期基准](PROJECT_BASELINE.md) 和 [V5 仿真迭代及失败记录](docs/iteration5.md)。默认运行 [ManualV5](rl/end_to_end/manual_v5.py)，保留原版 [DRIVE 06 H5](rl/drive.json) 和 [V4 首跳](rl/manual.json)，增加独立的 [下落恢复网络](rl/drop5.json)、斜向落地修正、承重后连跳和深侧翻自救。硬件目录仅有原先行驶网的只读验证，跳跃未接入固件。04 和 05 保留原样。

## F407 原 04 输入核对

[只读固件与读数说明](docs/input04.md) 包含新镜像、读数入口和测试范围。底盘两路 CAN 都保持静默，ON 和 R 只能验证命令及内部状态，不能让电机起立。请区分本次 `build/input04` 和旧的 `build/chassis` 产物。

## 打开仿真

双击 [open_simulation.cmd](open_simulation.cmd) 进入平地，[open_rmuc2027.cmd](open_rmuc2027.cmd) 进入赛场，[open_rmuc2027_double.cmd](open_rmuc2027_double.cmd) 从中心两级台阶前起步。[第一人称赛场](open_rmuc2027_fpv.cmd) 可直接从车上视角开始。确认窗口标题为 Manual jump V5，旧窗口不会自动加载新代码。所有驾驶入口共用一套控制器，窗口失焦释放按键。

| 操作 | 行为 |
|---|---|
| 7 或小键盘 7 | 点按请求一次。按住时恢复后继续跳。W 和 7 同时按住且加速跳落地满足双轮承重等条件时，允许直接衔接下一跳。松开结束连跳，已发起的单跳继续完成。 |
| W / S，配合 Shift | 前进 / 后退参考 2.0 m/s，Shift 为 2.2 m/s。直行按 7 时可保持 W，需停车就松 W。 |
| A / D，Q / E | 转向 ±2 rad/s，按住 Q 或 E 请求原地旋转 ±8 rad/s。转向或反向行驶时暂不支持起跳。 |
| X / C，Z | 按住连续升降，17 至 34 cm。Z 回 22 cm。跳前自动调整至准备高度，恢复后还原。 |
| 空格，R | 空格请求停车并停止连跳。R 切换使能，失能清空请求。 |
| 1 / F，0 / 8 / 9，J / T | 平地 / 自由赛场，6 / 10 / 20 cm 台阶，公路 / 两级台阶。只改变起始场景。 |
| 2 至 6 | 倒地自救对照。落地后按 R。倒扣动作会用到前部细杆支撑，未验证实车强度。 |
| 鼠标左拖 / 右拖 / 滚轮 / Home | 旋转、平移、缩放、重置视角 |
| B | 切换第一人称和跟随视角。第一人称相机固连底盘，未做实车标定。 |
| V / H / G，N | 赛场俯视、细节、氮气弹簧可视化，N 重置场景并换种子 |

**先在平地试。** 按 1，等车身平衡，按住 W 后点按 7。再长按 7，观察 Jumps started 是否在落稳后递增。松 7 保持 W，确认继续正常行驶。默认 22 cm 响应最快，其他高度有额外调整时间。PRELOAD 显示准备原因和已等待时间，JUMP 表示动作已经开始，LAND 表示落地恢复。使用同一套按键逻辑。稳定直行和加速转巡航时可直接请求动作。刚开始移动、改变腿长或姿态未稳时有等待。起跳由人判断，系统不会发现墙或台阶后自动起跳、等待台缘或按距离刹车。两级短台面仍是实验场景，不能用平地多跳通过来推定能过两级。

**碰地后看状态。** DESCENT 表示下落恢复，最长 440 ms，期间按 7 会拒绝且不排队。TILT LOCK 表示倾角保护。轻度保护在重新直立静止 0.5 s 后解锁，需重新按方向键。严重倾斜或无法恢复时，若已使能，先按 R 失能，等车停稳再按 R 尝试自救。OFF 时只需停稳后按一次 R。Body now 显示当前接触，history 保留历史峰值部位。两侧通道已修正碰撞，固定上装直立仍过高。

**对照版本。** [V4 启动器](open_simulation_v4.cmd) 或给原入口加 `--v4` 可回到 [V4](docs/landing04.md) 控制与原高度场。用 `open_simulation.cmd --legacy-jump` 对照旧测距跳跃，`--baseline` 对照 05 旧行驶控制。V3 的结果保留在 [人工跳跃基线](docs/manual.md)。旧版的 [回归报告](docs/landing.md)、[行进台阶](docs/rolling_steps.md)、[接触与按键](docs/contact_and_jump.md)、[双跳记录](docs/double.md) 和 [STEP02](docs/step02.md) 只解释历史行为。实车接口见 [行驶记录](docs/drive02.md) 与 [控制契约](docs/contract.md)。

## 本机复现

以下命令从 06 根目录执行。训练入口每个标签使用新目录，不自动切换当前权重。

```powershell
$py='D:/StackForce/SimReady/training-data/environments/mjlab-1.6.0-cuda/Scripts/python.exe'
Set-Location rl/end_to_end
# V5 训练与专项复现见 docs/iteration5.md
& $py -B check_version5.py
& $py -B check_version5.py --routes
& $py -B check_blind_step.py --v5 --tag local5
& $py -B verify_drop5.py
# V4 使用当前首跳模型，训练复现见 docs/landing04.md
& $py check_blind_step.py --tag local
& $py check_manual_replay.py --tag local --nearby 45
& $py check_manual_policy.py
& $py check_manual_routes.py --n 3 --tag local
& $py check_manual_support.py --controller manual_live:ManualLive --active --tag local
& $py explore.py --rmuc --smoke
# 以下为独立行驶、旧版跳跃和固件对照
& $py train_drive.py --tag experiment03 --frames 5 3 1 --iters 120 --worlds 128 --seed 6106
& $py evaluate_drive.py experiment03/h5/drive_120.onnx experiment03/h3/drive_120.onnx experiment03/h1/drive_120.onnx
& $py check_history.py experiment03 120
& $py check_passive_drop.py
& $py check_passive_drop.py --plot
& $py check_jump_button.py
& $py check_rolling_steps.py
& $py check_free_routes.py
& $py check_refusal.py
& $py check_returns.py
& $py tail_support.py
& $py check_contact_training.py
& $py check_maneuvers.py
& $py check_step_keys.py
& $py check_double.py
& $py evaluate_quick.py
& $py check_step_policy.py
& $py verify_drive.py
& $py explore.py --smoke
Set-Location ../..
& $py simulation/rmuc2027/verify_geometry.py
& $py simulation/rmuc2027/verify_centre.py
& $py firmware/check_io.py
```

`check_history.py` 以当前 5 帧策略生成统一回放，比较指定训练目录的估计器。`check_maneuvers.py` 验证旧版动作，`verify_drive.py` 另外检查 drive02 报告与已生成固件。新策略通过评审后，使用 `select_drive.py 标签/h5/drive_120.onnx` 更新清单，在 firmware 目录运行 `.\build.ps1 -Regenerate` 生成并验证 C 代码，然后再执行整套回归。恢复本次配置时选择 `drive02/h5/drive_120.onnx`。修改帧数会改变 C 数组和头文件，必须一起重新生成。

本机环境为 MJLab 1.6.0，MuJoCo 和 MuJoCo Warp 3.11.0，Warp 1.14.0，Torch 2.7.0+cu128，ONNX 1.23.2，ONNX Runtime 1.23.2。固件引用相邻 04 工程、ARMClang、X-CUBE-AI 10.2.0。场地资产保留本地副本和 [来源说明](simulation/rmuc2027/NOTICE.md)。不发布原始 CAD。
