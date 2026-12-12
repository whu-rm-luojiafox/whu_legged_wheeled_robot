#include "chassis_step.h"
#include "chassis_types.h"
#include "chassis_tuning.h"
#include "chassis_observer.h"
#include "chassis_mode.h"
#include "chassis_motion.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_control.h"

/* 模式更新后取本拍的行为条件。普通锁位允许部分攀爬阶段，退离只允许常规平衡。 */
static void plan_targets(chassis_move_t *c, const chassis_parameters_t *params, float dt_s)
{
    const uint8_t left = c->flag_info.suspend_flag_L == ON_GROUND;
    const uint8_t right = c->flag_info.suspend_flag_R == ON_GROUND;
    const chassis_behavior_input_t input = {
        .command = &c->command,
        .mode = &c->mode,
        .posture = &c->chassis_posture_info,
        .odometry = &chassis_odometry,
        .relative_deg = c->gimbal_yaw_motor.relative_angle,
        .dt_s = dt_s,
        .now_ms = c->cycle_ms,
        .both_ground = left && right,
        .any_ground = left || right,
        .balancing = chassis_is_balancing_on_ground(c),
        .allow_hold = chassis_is_enabled_on_ground(c) && c->mode.chassis_balancing_mode == BALANCING_READY &&
                      c->mode.sport_mode == NORMAL_MOVING_MODE && chassis_climb_allows_position_hold() &&
                      !chassis_recovery_is_active() && !c->command.recovery_flag,
    };

    chassis_motion_update(&input, &params->motion, &c->reference);
    chassis_mode_set_targets(&c->mode, params->jump.prepare_rad, &c->reference);
    chassis_climb_update(&input, &c->reference);

    /* 保留已有调试字段。行为模块自身不写电机或观测状态。 */
    c->gimbal_yaw_motor.relative_angle_init = params->motion.forward_deg;
    c->gimbal_yaw_motor.relative_limit = chassis_follow.error_deg;
    if (input.any_ground)
        c->chassis_posture_info.foot_roll_angle = input.posture->roll_angle;
}

/* 板上和主机回放共用的单周期入口。只处理已采集的数据，不等待外设。 */
void chassis_step(chassis_move_t *chassis, float dt_s, uint8_t mit_mask, uint8_t link_fresh)
{
    const chassis_parameters_t *params = chassis_tuning_sample();
    chassis->reference = (chassis_reference_t){0};
    chassis_mode_update(chassis, chassis->cycle_ms);

    plan_targets(chassis, params, dt_s);
    chassis_recovery_update(chassis, dt_s, mit_mask);
    chassis_reference_commit(&chassis->reference, &chassis->chassis_posture_info, link_fresh);

    chassis_control_calculate(chassis, &chassis_odometry, params, dt_s);
    chassis_recovery_apply(chassis);
    chassis_control_map(chassis, dt_s);
}
