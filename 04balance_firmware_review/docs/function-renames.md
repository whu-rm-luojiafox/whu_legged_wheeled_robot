# 函数改名对照

本表列出 2026-12-12 重构时调整的函数名，包括文件内的静态函数。按旧名称查找可迁移调试断点或外部调用。表中的源文件包含对应定义。

`flash_erase_address` 沿用原名，返回值改为 `int8_t`，成功为 0，失败为 -1。`flash_write_range` 的结束地址是允许写入的最后一个字地址，长度以 32 位字计。

| 旧名称 | 新名称 | 源文件 |
| --- | --- | --- |
| `Get_battery_voltage` | `battery_voltage_get` | [chassis/battery_voltage_task.c](../src/chassis/application/power/battery_voltage_task.c) |
| `RC_cmd_to_calibrate` | `calibration_handle_rc_command` | [common/calibrate_task.c](../src/common/application/calibrate_task.c) |
| `chassisClimbAllowsPositionHold` | `chassis_climb_allows_position_hold` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `chassisClimbGetState` | `chassis_climb_get_state` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `chassisClimbLengthOnly` | `chassis_climb_is_length_only` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `chassisClimbProcess` | `chassis_climb_update` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `chassisCollisionIsActive` | 直接判断 `chassis_collision.state != COLLISION_IDLE` | [chassis/chassis_motion.c](../src/chassis/module/motion/chassis_motion.c) |
| `chassisCollisionProcess` | `chassis_collision_update` | [chassis/chassis_collision.c](../src/chassis/module/behavior/chassis_collision.c) |
| `Chassis_Status_Detect` | `chassis_contact_update` | [chassis/chassis_contact.c](../src/chassis/module/estimation/chassis_contact.c) |
| `chassisControlCalculate` | `chassis_control_calculate` | [chassis/chassis_control.c](../src/chassis/module/control/chassis_control.c) |
| `chassisControlLegAngleReference` | `chassis_control_get_leg_angle_reference` | [chassis/chassis_control.c](../src/chassis/module/control/chassis_control.c) |
| `chassisControlInit` | `chassis_control_init` | [chassis/chassis_control.c](../src/chassis/module/control/chassis_control.c) |
| `chassisControlMap` | `chassis_control_map` | [chassis/chassis_control.c](../src/chassis/module/control/chassis_control.c) |
| `chassisIsBalancingOnGround` | `chassis_is_balancing_on_ground` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `chassisIsEnabledOnGround` | `chassis_is_enabled_on_ground` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `chassisModeInit` | `chassis_mode_init` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `chassisModeSetTargets` | `chassis_mode_set_targets` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `chassisModeUpdate` | `chassis_mode_update` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `chassisMotionUpdate` | `chassis_motion_update` | [chassis/chassis_motion.c](../src/chassis/module/motion/chassis_motion.c) |
| `chassisMotorSend` | `chassis_motor_send` | [chassis/motor_cmd.c](../src/chassis/service/motor_cmd.c) |
| `chassisObserverInit` | `chassis_observer_init` | [chassis/chassis_observer.c](../src/chassis/module/estimation/chassis_observer.c) |
| `chassisObserverUpdate` | `chassis_observer_update` | [chassis/chassis_observer.c](../src/chassis/module/estimation/chassis_observer.c) |
| `chassisRecoveryApply` | `chassis_recovery_apply` | [chassis/chassis_recovery.c](../src/chassis/module/behavior/chassis_recovery.c) |
| `chassisRecoveryBalanceScale` | `chassis_recovery_balance_scale` | [chassis/chassis_recovery.c](../src/chassis/module/behavior/chassis_recovery.c) |
| `chassisRecoveryIsActive` | `chassis_recovery_is_active` | [chassis/chassis_recovery.c](../src/chassis/module/behavior/chassis_recovery.c) |
| `chassisRecoveryJointTorqueLimit` | `chassis_recovery_joint_torque_limit` | [chassis/chassis_recovery.c](../src/chassis/module/behavior/chassis_recovery.c) |
| `chassisRecoveryUpdate` | `chassis_recovery_update` | [chassis/chassis_recovery.c](../src/chassis/module/behavior/chassis_recovery.c) |
| `ChassisVelocityKF_Get` | `chassis_velocity_kf_get` | [chassis/kalman_service.c](../src/chassis/service/kalman_service.c) |
| `ChassisVelocityKF_Init` | `chassis_velocity_kf_init` | [chassis/kalman_service.c](../src/chassis/service/kalman_service.c) |
| `ChassisVelocityKF_SetStationary` | `chassis_velocity_kf_set_stationary` | [chassis/kalman_service.c](../src/chassis/service/kalman_service.c) |
| `ChassisVelocityKF_Update` | `chassis_velocity_kf_update` | [chassis/kalman_service.c](../src/chassis/service/kalman_service.c) |
| `climbClamp` | `fp32_constrain`（公共限幅） | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbConditionHold` | `climb_condition_hold` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbEnterAbort` | `climb_enter_abort` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbEnterReturn` | `climb_enter_return` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbEnterState` | `climb_enter_state` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbReleasePositionLock` | 并入 `chassis_climb_update` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbReset` | `climb_reset` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbSetLegLength` | `climb_set_leg_length` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbSetLegTargets` | `climb_set_leg_targets` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbSmoothLength` | `climb_smooth_length` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `climbTimePassed` | 并入 `climb_condition_hold` | [chassis/chassis_climb.c](../src/chassis/module/behavior/chassis_climb.c) |
| `get_next_flash_address` | `flash_next_sector_address` | [common/bsp_flash.c](../src/common/bsp/boards/bsp_flash.c) |
| `ger_sector` | `flash_sector_for_address` | [common/bsp_flash.c](../src/common/bsp/boards/bsp_flash.c) |
| `flash_write_muli_address` | `flash_write_range` | [common/bsp_flash.c](../src/common/bsp/boards/bsp_flash.c) |
| `imu_cali_slove` | `imu_apply_calibration` | [chassis/ins_task.c](../src/chassis/application/sensors/ins_task.c) |
| `IMU_Param_Correction` | `imu_apply_mount_calibration` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `IMU_Temperature_Ctrl` | `imu_update_temperature` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `BodyFrameToEarthFrame` | `ins_body_to_earth` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `INS_cali_gyro` | `ins_calibrate_gyro` | [chassis/ins_task.c](../src/chassis/application/sensors/ins_task.c) |
| `EarthFrameToBodyFrame` | `ins_earth_to_body` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `EularAngleToQuaternion` | `ins_euler_to_quaternion` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `get_INS_angle_point` | `ins_get_angles` | [chassis/ins_task.c](../src/chassis/application/sensors/ins_task.c)、[gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `get_INS_quat_point` | `ins_get_quaternion` | [chassis/ins_task.c](../src/chassis/application/sensors/ins_task.c) |
| `get_INS` | `ins_get_state` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `QuaternionUpdate` | `ins_integrate_quaternion` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `QuaternionToEularAngle` | `ins_quaternion_to_euler` | [gimbal/ins_task.c](../src/gimbal/application/sensors/ins_task.c) |
| `INS_set_cali_gyro` | `ins_set_gyro_calibration` | [chassis/ins_task.c](../src/chassis/application/sensors/ins_task.c) |
| `ist8310_GPIO_init` | `ist8310_gpio_init` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `ist8310_IIC_read_single_reg` | `ist8310_read_register` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `ist8310_IIC_read_muli_reg` | `ist8310_read_registers` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `ist8310_RST_H` | `ist8310_reset_high` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `ist8310_RST_L` | `ist8310_reset_low` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `ist8310_IIC_write_single_reg` | `ist8310_write_register` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `ist8310_IIC_write_muli_reg` | `ist8310_write_registers` | [common/ist8310_port.c](../src/common/drivers/imu/ist8310_port.c) |
| `OLED_check_ack` | `oled_check_ack` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_com_reset` | `oled_com_reset` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_display_off` | `oled_display_off` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_display_on` | `oled_display_on` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_draw_line` | `oled_draw_line` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_draw_point` | `oled_draw_point` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_init` | `oled_init` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_LOGO` | `oled_logo` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_operate_gram` | `oled_operate_gram` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_printf` | `oled_printf` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_refresh_gram` | `oled_refresh_gram` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_set_pos` | `oled_set_pos` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_show_char` | `oled_show_char` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_show_graphic` | `oled_show_graphic` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `OLED_show_string` | `oled_show_string` | [chassis/oled.c](../src/chassis/drivers/display/oled.c) |
| `quatToFullPitch` | `quaternion_to_full_pitch` | [chassis/ins_task.c](../src/chassis/application/sensors/ins_task.c) |
| `chassis_set_mode` | 合入 `chassis_mode_update` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `chassis_mode_change_control_transit` | 合入 `chassis_mode_update` | [chassis/chassis_mode.c](../src/chassis/module/behavior/chassis_mode.c) |
| `Supportive_Force_Calculate` | `update_support_forces` | [chassis/chassis_contact.c](../src/chassis/module/estimation/chassis_contact.c) |

## 云台接口与状态迁移（2026-12-19）

| 旧名称或旧入口 | 当前入口 | 说明 |
| --- | --- | --- |
| `get_gimbal_data` | `gimbal_state_snapshot` | 不再返回可写对象指针；快照含偏航、俯仰、模式、自瞄使能和序号。 |
| `get_chassis_data_point` | `gimbal_link_tx_snapshot` | UART 任务取得控制帧、运动快照和诊断的统一副本；返回是否有效，序号在帧内，零是可回绕的正常值。 |
| `get_remote_control_point` | `remote_input_read` | 公共输入改为 `remote_input_t` 快照；读取在临界区完成。 |
| `RC_data_is_error` | `remote_control_is_error` | 保留异常值回退逻辑，接口名统一为云台输入模块。 |
| `slove_RC_lost`、`slove_data_error` | `remote_control_restart` | 拼写和重复入口合并。 |
| `RC_restart`、`RC_unable`（公共调用） | `remote_control_restart`、`remote_control_disable` | 公共头文件不再暴露 BSP 调用。 |
| `gimbal_command_enabled` | `gimbal_operator_input_t.command_enabled` | 键控使能由 `gimbal_operator_state_t` 锁存，周期只消费显式输入。 |
| `gimbal_command_auto_aim_enabled` | `gimbal_operator_input_t.auto_aim_enabled` | 自瞄锁存由操作者输入模块产生，射击和指令不再读隐藏全局。 |
| `gimbal_control_t.gimbal_rc_ctrl` | `gimbal_operator_state_t` / `gimbal_operator_input_t` | 接收样本先转为命名动作和锁存状态，控制状态不再持有遥控指针。 |
| `gimbal_control_t.gimbal_yaw_motor` | `gimbal_control_t.gimbal_yaw_feedback` | 云台板只驱动俯仰，偏航只保留角度、角速度和自瞄反馈，不再携带未使用的 PID 和模式。 |
| `gimbal_motor_t` | `gimbal_pitch_motor_t` | 仅俯仰电机需要 PID、模式和角度设定。 |
| `gimbal_control` 中未使用的相对角、角速度设定和上一拍自瞄字段 | 删除 | 当前控制只用绝对角、角速度反馈和当拍自瞄；避免状态中保留没有消费者的数据。 |
| `gimbal_apply_keyboard`、`gimbal_apply_remote_motion` | `gimbal_operator_update`、`gimbal_command_*` | 键位到动作的映射与动作到控制指令的映射分开。 |
| `shoot_control_loop` | `shoot_step` | 返回只读状态；输入改为 `gimbal_operator_input_t`。 |
| `shoot_Init` | `shoot_init` | 统一小写下划线命名，并清零持久边沿状态。 |
| `shoot_control`（公开全局） | `shoot_step` 返回只读指针 | 定义保留为文件内静态，计时、连发、摩擦轮和边沿状态移入结构体。 |
| `gimbal_cycle_init`、`gimbal_cycle_step(remote)` | `gimbal_cycle_init_state`、`gimbal_cycle_step(state, input, output)`、`gimbal_cycle_finalize` | 状态、输入、时间、运动样本和输出全部显式传入；周期不再包含全局对象或设备访问。 |
| `gimbal_task` 内 `init_time`、`init_stop_time` 静态量 | `gimbal_mode_state_t` | 通过复位接口恢复。 |
| `gimbal_task` 内 `pitch_channel` 静态量 | 函数局部变量 | 每拍从输入重新计算，不需要保存。 |
| `gimbal_motion_runtime_*` | `gimbal_link_tx_*`、`gimbal_cycle_state.motion_cycle` | 删除独立运动发布模块，发送帧与运动快照合并为一次发布。 |
| `RC_ctrl_t` 的 26 字节 packed 布局 | `remote_input_t` | 容量为 16 通道、8 拨杆并带能力位和样本序号；不再是协议线格式，外部调试脚本需更新。 |

`gimbal_control`、`chassis_data`、`gimbal_motion_cycle` 等旧调试符号不再作为独立全局对象保留；任务状态位于 `gimbal_cycle_state`，调试器可查看其中的 `control`、`command`、`motion_cycle` 等字段。`gimbal_link_tx.c` 保存完整发送帧；UART 发送前只做门控，不修改帧内运动字段。板间命令帧和裁判帧在帧头后增加 CRC16，帧长保持 52 和 8 字节；旧固件的零填充帧不能与新版混用。`gimbal_remote_snapshot` 成对读取遥控输入和运动状态；`gimbal_link_diagnostics_snapshot` 汇总 UART 接收错误、DMA 提交错误、CRC 错误和运动发送诊断。原有底层计数符号继续保留。

## 底盘字段迁移

`522dbc5` 到 `ffa7e2e` 保留了 `chassis_move` 的 1,944 字节布局。对照 ELF 调试信息，`chassis_move`、`chassis_posture_info_t`、`torque_info_t`、`chassis_reference_t` 共 146 个原有成员的偏移一致。新版 ELF 的绝对地址仍可能变化。

| 原字段 | 当前推荐字段 | 兼容性 |
| --- | --- | --- |
| `yaw_angle_sett` | `yaw_ref_rad` | 同一存储的别名，航向目标镜像，rad |
| `forque_L` / `forque_R` | `projected_force_left_n` / `projected_force_right_n` | 同一存储的别名，投影力，N |

保留全局变量 `climbContext`。若监视窗口使用以下内部成员，需要更新字段路径。`climbContext.state` 和阶段编号保持不变。

| 旧成员 | 新成员 |
| --- | --- |
| `stateTick` / `conditionTick` | `state_start_ms` / `condition_start_ms` |
| `normalLegLength` / `motionStartLength` | `normal_length_m` / `motion_start_m` |
| `abortHoldLength` | `abort_hold_m` |
| `lastLengthSetL` / `lastLengthSetR` | `last_left_m` / `last_right_m` |
| `returnStartLengthL` / `returnStartLengthR` | `return_left_m` / `return_right_m` |
| `lengthTargetValid` / `riserDetected` / `lastCommand` | `target_valid` / `riser_detected` / `last_command` |

`motor_cmd_task` 的定义与声明移至 [set_power_task.c](../src/chassis/application/power/set_power_task.c) 与同名头文件。删除未注册且函数体为空的 `send_setpower_task`。原电机分组发送入口保留在 [motor_cmd.c](../src/chassis/service/motor_cmd.c)。

## 本轮接口与调试字段

`c40eb75` 到 `b8ab371` 新增 10 个目标来源枚举。底盘 ELF 中 `chassis_move` 从 1,944 字节增至 1,952 字节。比对 ARMClang 的 DWARF，`chassis_move`、`chassis_posture_info_t`、`torque_info_t` 与 `chassis_reference_t` 合计 149 个旧成员偏移未变。若外部工具按固定字节数读取整个对象，应更新长度，并重新加载本次生成的 ELF。

| 历史名 | 推荐写法 |
| --- | --- |
| `leg_L_length_pid`、`leg_R_length_pid`、`chassis_roll_pid` | `controllers.left_length`、`controllers.right_length`、`controllers.roll` |
| `swing_velocity_active`、`swing_rate_L`、`swing_rate_R` | `swing.active`、`swing.left_rad_s`、`swing.right_rad_s` |
| `foot_speed_KF`、`foot_distance_K` | 姿态结构的 `speed_m_s`、`distance_m` |
| `CONSTACTING_LEGS`、`CONSTACTING_LEGS_2` | `RETRACTING_LEGS`、`RETRACTING_AFTER_EXTENSION`，保留旧宏与编号 |
| `CHASSIS_TASK_INIT_TIME`、`WHEEL_RADIUS` | `CHASSIS_TASK_INIT_MS`、`CHASSIS_WHEEL_RADIUS_M` |
| `JOINT_TORQUE_LIMIT`、`MAX_FOOT_OUTPUT` | `CHASSIS_JOINT_LIMIT_NM`、`WHEEL_OUTPUT_LIMIT_NM` |
| `FEED_f`、`FORWARD_TORQUE` | `LEG_SUPPORT_FEEDFORWARD_N`、`LEG_FORWARD_TORQUE_NM` |
| `MAX_ACCL`、`MAX_ACCL_JOINT` | `WHEEL_MOTION_LIMIT_NM`、`JOINT_MOTION_LIMIT_NM` |

旧结构字段与新名称共用存储。编译期配置宏按表中名称迁移。`chassis_reference.c/.h` 从 `module/control/` 移到 `module/state/`。模式、恢复与控制的调用示例见 [chassis_step.c](../src/chassis/application/runtime/chassis_step.c)，启动及离线回放使用 `chassis_step_init`。
