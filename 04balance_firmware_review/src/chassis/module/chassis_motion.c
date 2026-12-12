#include "chassis_types.h"
#include "chassis_tuning.h"
#include "chassis_motion.h"
#include "chassis_follow.h"
#include "chassis_mode.h"
#include "chassis_observer.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_collision.h"
#include "chassis_power.h"
#include "arm_math.h"
#include <math.h>

chassis_follow_t chassis_follow;
chassis_position_t chassis_position;

static void chassis_update_stop_position(chassis_move_t *chassis, float dt_s);
static void chassis_update_yaw_follow(chassis_move_t *chassis, float move_deg, float dt_s);

static void update_translation(chassis_move_t *chassis, float normalized_speed)
{
    const uint8_t on_ground =
        chassis->flag_info.suspend_flag_L == ON_GROUND && chassis->flag_info.suspend_flag_R == ON_GROUND;
    const uint8_t allow_translation = chassis->mode.sport_mode != NONE && on_ground &&
                                      fabs(chassis->chassis_data_->wz_set) < CHASSIS_RC_WZ_DEADLINE;
    if (!allow_translation)
    {
        chassis->chassis_posture_info.foot_speed_set = 0.0f;
        return;
    }

    chassis->chassis_posture_info.foot_speed_set =
        chassis_position_speed_request(fp32_constrain(normalized_speed * normal_move_scale, -2.2f, 2.2f));
    chassis_power_limit(chassis);
}

/* 按横滚角做对称补偿，两腿都受可用行程限制。 */
static void update_leg_targets(chassis_move_t *chassis)
{
    chassis->chassis_posture_info.roll_angle_set = 0.0f;

    chassis->chassis_posture_info.ideal_high = fp32_constrain(chassis->chassis_data_->high_set, 0.17f, 0.34f);
    float height = chassis->chassis_posture_info.ideal_high;
    float offset = 0.0f;
    if (chassis->flag_info.suspend_flag_L != OFF_GROUND || chassis->flag_info.suspend_flag_R != OFF_GROUND)
    {
        float roll = chassis->chassis_posture_info.roll_angle;
        chassis->chassis_posture_info.foot_roll_angle = roll;
        offset = 0.24f * arm_sin_f32(roll) / arm_cos_f32(roll);
    }
    const float available_offset = fminf(height - 0.17f, 0.34f - height);
    offset = fp32_constrain(offset, -available_offset, available_offset);
    chassis->chassis_posture_info.chassis_posture_L.leg_length_set = height - offset;
    chassis->chassis_posture_info.chassis_posture_R.leg_length_set = height + offset;
}

void chassis_motion_update(chassis_move_t *chassis, float dt_s)
{
    const chassis_data_t *cmd = chassis->chassis_data_;
    float speed = fminf(sqrtf(cmd->vx_set * cmd->vx_set + cmd->vy_set * cmd->vy_set), 2.8f);
    const float normalized_speed = cmd->vx_set >= 0.0f ? speed : -speed;
    float move_angle = atan2f(cmd->vy_set, cmd->vx_set) * 180.0f / PI;
    if (move_angle > 90.0f)
        move_angle -= 180.0f;
    else if (move_angle < -90.0f)
        move_angle += 180.0f;

    /* 碰撞退离可以覆盖速度，锁位和航向跟随都要读取覆盖后的目标。 */
    update_translation(chassis, normalized_speed);
    chassis_collision_update(chassis, dt_s);
    chassis_update_stop_position(chassis, dt_s);
    chassis_update_yaw_follow(chassis, move_angle, dt_s);
    update_leg_targets(chassis);
}

static void chassis_update_stop_position(chassis_move_t *chassis, float dt_s)
{
    chassis_position_input_t input = {0};
    /* 攀爬模块允许锁位的阶段，移动指令仍可释放停车点。 */
    input.allowed = chassis_is_enabled_on_ground(chassis) &&
                    chassis->mode.chassis_balancing_mode == BALANCING_READY &&
                    chassis->mode.sport_mode == NORMAL_MOVING_MODE && chassis_climb_allows_position_hold() &&
                    !chassis_recovery_is_active() && !chassis_collision_is_active() &&
                    !chassis->chassis_data_->recovery_flag && chassis_odometry.sample_valid &&
                    fabsf(chassis->chassis_data_->wz_set) < CHASSIS_RC_WZ_DEADLINE;
    input.dt_s = dt_s;
    input.command_speed_m_s = chassis->chassis_posture_info.foot_speed_set;
    input.measured_speed_m_s = chassis_odometry.speed_m_s;
    input.distance_m = chassis_odometry.distance_m;
    chassis_position_step(&chassis_position, &input);
    chassis->chassis_posture_info.position_lock_flag = chassis_position.locked;
    chassis->chassis_posture_info.position_lock_state = chassis_position.locked;
    chassis->chassis_posture_info.target_distance_set = chassis_position.reference_m;
    chassis->chassis_posture_info.foot_distance_set = chassis_position.reference_m;
}

static void chassis_update_yaw_follow(chassis_move_t *chassis, float move_deg, float dt_s)
{
    chassis_follow_input_t input = {0};
    const fp32 forward_deg = tune_gimbal_forward_deg;
    if (isfinite(forward_deg) && forward_deg >= -180.0f && forward_deg <= 180.0f)
        chassis->gimbal_yaw_motor.relative_angle_init = forward_deg;
    input.dt_s = dt_s;
    input.allowed = chassis_is_enabled_on_ground(chassis) && chassis->mode.sport_mode != NONE;
    input.auto_inhibited = chassis->chassis_data_->auto_flag != 0u || chassis_collision_is_active();
    input.relative_deg = chassis->gimbal_yaw_motor.relative_angle;
    input.zero_deg = chassis->gimbal_yaw_motor.relative_angle_init;
    /* 无平移指令时朝向云台，忽略死区内 atan2 得到的不稳定方向。 */
    input.move_deg = chassis->chassis_posture_info.foot_speed_set != 0.0f ? move_deg : 0.0f;
    input.yaw_rad = chassis->chassis_posture_info.yaw_angle_total;
    input.manual_rate_rad_s = chassis->chassis_data_->wz_set;
    input.kp_rad_s_per_deg = tune_follow_kp;
    input.rate_limit_rad_s = tune_follow_rate_limit;
    input.accel_rad_s2 = tune_follow_accel;
    input.filter_s = tune_follow_filter_s;
    chassis_follow_step(&chassis_follow, &input);
    chassis->chassis_posture_info.yaw_angle_sett = chassis_follow.angle_ref_rad;
    if (chassis_collision_is_active())
        chassis->chassis_posture_info.yaw_angle_sett = chassis_collision.heading_rad;
    chassis->chassis_posture_info.yaw_gyro_set = chassis_follow.rate_ref_rad_s;
    chassis->chassis_posture_info.yaw_lock_flag = !chassis_follow.heading_locked;
    chassis->gimbal_yaw_motor.relative_limit = chassis_follow.error_deg;
}
