#include "chassis_tuning.h"
#include "chassis_config.h"

#include <math.h>

/* 横滚积分与平衡参考。NaN 让腿角参考沿用腿长插值。 */
volatile float tune_roll_ki = ROLL_PID_KI;
volatile float tune_roll_i_limit = ROLL_PID_IOUT;
volatile float tune_balance_pitch_rad = BALANCE_PITCH_DEFAULT_RAD;
volatile float tune_balance_leg_ground_rad = NAN;
volatile float tune_lqr_cross_leg_scale = 1.0f;

/* 水平质心偏置前馈，启动时关闭。 */
volatile uint8_t tune_com_ff_enable = 0u;
volatile float tune_com_ff_moment = 0.0f;

/* 航向跟随与平移。 */
volatile float tune_follow_kp = FOLLOW_KP_RAD_S_PER_DEG;
volatile float tune_follow_rate_limit = FOLLOW_MAX_RATE_RAD_S;
volatile float tune_follow_accel = FOLLOW_RATE_ACCEL_RAD_S2;
volatile float tune_follow_filter_s = FOLLOW_ERROR_FILTER_S;
volatile float tune_gimbal_forward_deg = CHASSIS_GIMBAL_FORWARD_DEG;
float normal_move_scale = 1.0f;

/* 每组依次是 P、D。保留左右腿和两个阶段各自独立的 RAM 参数。 */
float jump_stand_PD_L[2] = {30000000.0f, 10.0f};
float jump_stand_PD_R[2] = {30000000.0f, 10.0f};
float jump_canstacting_PD_L[2] = {30000000.0f, 10.0f};
float jump_canstacting_PD_R[2] = {30000000.0f, 10.0f};
