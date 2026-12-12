#ifndef CHASSIS_RECOVERY_CONFIG_H
#define CHASSIS_RECOVERY_CONFIG_H

#define FALL_PITCH_RAD 0.80f
#define FALL_ROLL_RAD 0.70f

/* 起立/自救：双腿的对地角到位后开始缩腿。 */
#define LEG_SWING_MOTOR_SPEED_RAD_S 0.80f
#define STARTUP_SWING_DIRECTION (-1.0f) /* 手摆实测：前到后时机身局部角沿负方向跨过 ±π。 */
#define STARTUP_SWING_TARGET_ANGLE_RAD 1.4f
#define STARTUP_LEG_ANGLE_MIN_RAD 1.2f /* 摆腿到位窗口使用对地角。 */
#define STARTUP_LEG_ANGLE_MAX_RAD (STARTUP_SWING_TARGET_ANGLE_RAD + 0.05f)
#define STARTUP_SWING_STALL_PROGRESS_RAD 0.015f /* 检查局部腿角，排除机身 pitch 的假进展。 */
#define STARTUP_SWING_STALL_TIME_S 1.5f
#define STARTUP_SWING_TIMEOUT_S 17.0f   /* 0.40 rad/s 下最长摆动约 14.1 s，另留跟踪余量。 */
#define STARTUP_SYNC_TIMEOUT_S 1.0f     /* 模式切换与四路新反馈的最长等待时间。 */
#define STARTUP_RETRACT_SPEED_M_S 0.40f /* 三次曲线峰值速度：缩短 20 cm 约需 1.0 s。 */
#define STARTUP_RETRACT_MIN_TIME_S 0.3f
#define STARTUP_LENGTH_TOLERANCE_M 0.03f /* 轨迹结束且腿长到位后交接，不再要求腿角到位。 */
#define STARTUP_SETTLE_TIME_S 0.15f
#define STARTUP_PHASE_TIMEOUT_S 10.0f
#define STARTUP_ANGLE_KP 8.0f            /* 虚拟腿角 PD，N*m/rad */
#define STARTUP_ANGLE_KD 0.6f            /* N*m/(rad/s) */
#define STARTUP_LEG_TORQUE_LIMIT_NM 4.0f /* 到位等待/收腿角度 PD 总限幅，不叠加固定积分偏置。 */
#define STARTUP_JOINT_TORQUE_LIMIT_NM 8.0f
#define STARTUP_JOINT_TORQUE_SLEW_NM_S 20.0f
#define STARTUP_LQR_BLEND_TIME_S 2.0f /* 交接时才从后摆角平滑回到配平角。 */

#endif
