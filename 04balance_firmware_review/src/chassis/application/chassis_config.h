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
#define CHASSIS_CONTROL_TIME_MS 2
#define CHASSIS_COMMAND_TIMEOUT_MS 100u
#define CHASSIS_JOINT_FRESH_MS 20u
#define CHASSIS_PERIOD_BUDGET_US 5000u /* 统计阈值，不控制调度。 */
#define CHASSIS_MIN_HEIGHT_M 0.17f
#define CHASSIS_MAX_HEIGHT_M 0.34f

/* 跟随模式的旋转输入死区。 */
#define CHASSIS_RC_WZ_DEADLINE 0.5f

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
