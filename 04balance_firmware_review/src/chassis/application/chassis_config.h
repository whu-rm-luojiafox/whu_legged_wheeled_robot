#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* 云台朝向车头时的编码器角度，单位 °。 */
#define CHASSIS_GIMBAL_FORWARD_DEG -81.51f

/* 编译默认 PID 参数。复位会恢复默认，在线 RAM 写入不会修改源码。
 * tune_* 保持为独立标量，便于调试器按 ELF/DWARF 名称安全读写。 */
/* 跟随外环为角差 P + 相对转速 D + 云台速度前馈，不维护额外 PID 对象。 */
#define FOLLOW_KP_RAD_S_PER_DEG 0.10f
#define FOLLOW_MAX_RATE_RAD_S 1.5f
#define FOLLOW_RATE_ACCEL_RAD_S2 4.5f
#define FOLLOW_ERROR_FILTER_S 0.02f

/* 平衡俯仰参考初值，单位 rad。 */
#define BALANCE_PITCH_DEFAULT_RAD 0.0f
#define CHASSIS_DEFAULT_MOVE_SCALE 1.0f
#define CHASSIS_DEFAULT_TRANSLATION_SCALE 1.0f
#define CHASSIS_DEFAULT_YAW_SCALE 1.0f
#define CHASSIS_DEFAULT_CROSS_LEG_SCALE 1.0f
#define CHASSIS_DEFAULT_COM_FF_ENABLE 0u
#define CHASSIS_DEFAULT_COM_MOMENT_KG_M 0.0f

/* 站立跳跃。伸腿目标也是阶段切换门槛，收腿单独保留到位余量。 */
#define CHASSIS_DEFAULT_JUMP_ANGLE_RAD 0.174532f
#define CHASSIS_JUMP_EXTEND_PD {30000000.0f, 10.0f}
#define CHASSIS_JUMP_RETRACT_PD {30000000.0f, 10.0f}
#define JUMP_PREPARE_M 0.13f
#define JUMP_EXTEND_M 0.34f
#define JUMP_RETRACT_M 0.10f
#define JUMP_RETRACT_READY_M 0.11f
#define JUMP_LAND_M 0.15f
#define JUMP_EXTEND_MIN_MS 50u
#define JUMP_EXTEND_TIMEOUT_MS 500u
/* 收腿和落地均从开始收腿时计时。 */
#define JUMP_RETRACT_TIMEOUT_MS 300u
#define JUMP_LAND_MIN_MS 500u
#define JUMP_LAND_TIMEOUT_MS 2000u

#define BALANCE_LEG_GROUND_DEFAULT_RAD 0.2002f /* 无有效测量时的初始参考。 */
#define BALANCE_PITCH_LIMIT_RAD 0.15f
#define BALANCE_LEG_GROUND_LIMIT_RAD 0.31f /* 标定表最大参考为 0.302 rad。 */
#define BALANCE_LEG_LOCAL_LIMIT_RAD 0.31f
#define BALANCE_BIAS_SLEW_RAD_S 0.01f
#define BALANCE_LEG_GROUND_SLEW_RAD_S 0.5f
#define BALANCE_LEG_LENGTH_FILTER_TAU_S 0.04f
#define COM_FF_MAX_MOMENT_KG_M 0.10f
#define COM_FF_MAX_LEG_TORQUE_NM 0.50f
#define COM_FF_SLEW_NM_S 0.50f

/* 左右腿分别保存腿长 PID 默认值。 */
#define LEG_L_SET_PID_KP 350.0f
#define LEG_L_SET_PID_KI 1.05f
#define LEG_L_SET_PID_KD 380.0f
#define LEG_L_SET_PID_IOUT 30.0f

#define LEG_R_SET_PID_KP 350.0f
#define LEG_R_SET_PID_KI 1.05f
#define LEG_R_SET_PID_KD 380.0f
#define LEG_R_SET_PID_IOUT 30.0f

#define LEG_SET_PID_OUT 60.0f

/* 机体横滚 PID。 */
#define ROLL_PID_KP 220.0f
#define ROLL_PID_KI 0.08f
#define ROLL_PID_KD 1.0f /* Measured-rate damping, N/(rad/s). */
#define ROLL_PID_OUT 10.0f
#define ROLL_PID_IOUT 2.5f
/* Keep Ki's original per-4ms tuning convention, integrate using measured dt.
 * D uses measured roll rate, N/(rad/s), instead of differencing the angle. */
#define ROLL_PID_NOMINAL_DT_S 0.004f

/* 启动等待和循环尾延时均传给 vTaskDelay，单位为 tick。 */
#define CHASSIS_TASK_INIT_TIME 357
#define CHASSIS_DRIVE_STARTUP_MS 3000u
#define CHASSIS_DRIVE_INIT_GAP_MS 2u
#define CHASSIS_CONTROL_TIME_MS 2
#define CHASSIS_COMMAND_TIMEOUT_MS 100u
#define CHASSIS_JOINT_FRESH_MS 20u
#define CHASSIS_PERIOD_BUDGET_US 5000u /* 统计阈值，不控制调度。 */
#define CHASSIS_MIN_HEIGHT_M 0.17f
#define CHASSIS_MAX_HEIGHT_M 0.34f

/* 跟随模式的旋转输入死区。 */
#define CHASSIS_RC_WZ_DEADLINE 0.5f
#define CHASSIS_VECTOR_LIMIT_M_S 2.8f
#define CHASSIS_SPEED_LIMIT_M_S 2.2f
#define CHASSIS_ROLL_LEVER_M 0.24f

/* 轮腿控制限幅、轮半径（m）与前馈系数。 */
#define MAX_ACCL 13000.0f
#define MAX_ACCL_JOINT 18.0f
#define MAX_FOOT_OUTPUT 6.3
#define WHEEL_RADIUS 0.068f
#define FEED_f 0.0f

/* 角度换算，单位 rad。 */
#define PI2 6.28318530717959f
#define PI 3.14159265358979f
#define PI_2 1.57079632679489f

#endif
