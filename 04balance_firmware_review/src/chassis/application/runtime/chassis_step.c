#include "chassis_step.h"
#include "chassis_types.h"
#include "chassis_tuning.h"
#include "chassis_observer.h"
#include "chassis_mode.h"
#include "chassis_motion.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_recovery_config.h"
#include "chassis_control.h"
#include <math.h>

/* 保留既有波形符号。状态的组装与复位都在任务边界完成。 */
chassis_follow_t chassis_follow;
chassis_position_t chassis_position;
chassis_collision_t chassis_collision;
static const chassis_motion_state_t motion = {&chassis_follow, &chassis_position, &chassis_collision};

void chassis_step_init(chassis_move_t *c)
{
    chassis_mode_init(&c->mode);
    c->flag_info = (flag_info_t){0};
    c->reference = (chassis_reference_t){0};
    c->torque_info = (torque_info_t){0};
    c->mapping_info = (mapping_info_t){0};
    c->swing = (chassis_swing_t){0};
    chassis_motion_reset(&motion);
    chassis_climb_reset();
    chassis_recovery_reset();
    chassis_control_init(&c->controllers);
    chassis_tuning_reset();
    joint_motor_t *joints[] = {&c->joint_motor_1, &c->joint_motor_2, &c->joint_motor_3, &c->joint_motor_4};
    for (unsigned i = 0; i < 4; ++i)
    {
        joints[i]->last_motor_mode = joints[i]->motor_mode = MOTOR_NO_FORCE;
        joints[i]->velocity_native = 0u;
        joints[i]->velocity_set = joints[i]->torque_out = 0.0f;
    }
    c->foot_motor_L.last_motor_mode = c->foot_motor_L.motor_mode = MOTOR_NO_FORCE;
    c->foot_motor_R.last_motor_mode = c->foot_motor_R.motor_mode = MOTOR_NO_FORCE;
    c->foot_motor_L.torque_out = c->foot_motor_R.torque_out = 0.0f;
}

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
        .balancing = chassis_is_balancing_on_ground(&c->mode, &c->flag_info, &c->command),
        .allow_hold = chassis_is_enabled_on_ground(&c->mode, &c->flag_info) &&
                      c->mode.chassis_balancing_mode == BALANCING_READY &&
                      c->mode.sport_mode == NORMAL_MOVING_MODE && chassis_climb_allows_position_hold() &&
                      !chassis_recovery_is_active() && !c->command.recovery_flag,
    };

    chassis_motion_update(&motion, &input, &params->motion, &c->reference);
    chassis_mode_set_targets(&c->mode, params->jump.prepare_rad, &c->reference);
    chassis_climb_update(&input, &c->reference);

    /* 保留已有调试字段。行为模块自身不写电机或观测状态。 */
    c->gimbal_yaw_motor.relative_angle_init = params->motion.forward_deg;
    c->gimbal_yaw_motor.relative_limit = chassis_follow.error_deg;
    if (input.any_ground)
        c->chassis_posture_info.foot_roll_angle = input.posture->roll_angle;
}

/* 恢复模型读取上一拍的平衡参考。阶段更新后再确定本拍控制策略。 */
static chassis_control_policy_t control_policy(const chassis_move_t *c)
{
    const chassis_recovery_stage_e stage = chassis_recovery_stage();
    return (chassis_control_policy_t){
        .balance_scale = chassis_recovery_balance_scale(),
        .joint_limit_nm = chassis_recovery_joint_torque_limit(),
        .slew_nm_s = STARTUP_JOINT_TORQUE_SLEW_NM_S,
        .balancing = chassis_is_balancing_on_ground(&c->mode, &c->flag_info, &c->command),
        .recovering = stage != REC_IDLE,
        .block_torque = stage == REC_SYNC || stage == REC_WAIT,
        .length_only = chassis_climb_is_length_only(),
    };
}

/* 设备对象止于此处。上拍模式和承载力矩必须在覆盖发送缓存前读取。 */
static void calculate_outputs(chassis_move_t *c, const chassis_recovery_frame_t *recovery_frame,
                              const chassis_parameters_t *params, float dt_s)
{
    joint_motor_t *joints[] = {&c->joint_motor_1, &c->joint_motor_2, &c->joint_motor_3, &c->joint_motor_4};
    chassis_output_t out;
    chassis_control_frame_t frame = {
        .mode = &c->mode,
        .flags = &c->flag_info,
        .posture = &c->chassis_posture_info,
        .reference = &c->reference,
        .swing = &c->swing,
        .policy = control_policy(c),
        .pid = &c->controllers,
        .torque = &c->torque_info,
        .mapping = &c->mapping_info,
        .output = &out,
    };
    for (unsigned i = 0; i < 4; ++i)
    {
        const joint_motor_t *joint = joints[i];
        frame.previous_nm[i] = joint->velocity_native ? joint->torque_get : joint->torque_out;
        if (fabsf(joint->torque_out) >= CHASSIS_JOINT_LIMIT_NM - 0.01f)
            frame.actuator_limited = 1u;
    }

    chassis_control_calculate(&frame, &chassis_odometry, params, dt_s);
    chassis_recovery_apply(recovery_frame);
    chassis_control_map(&frame, dt_s);

    const chassis_motor_mode_e mode = c->mode.chassis_mode == ENABLE_CHASSIS ? MOTOR_FORCE : MOTOR_NO_FORCE;
    for (unsigned i = 0; i < 4; ++i)
    {
        joints[i]->last_motor_mode = joints[i]->motor_mode;
        joints[i]->motor_mode = mode;
        joints[i]->velocity_native = out.velocity_mode;
        joints[i]->velocity_set = i < 2 ? out.left_rate_rad_s : out.right_rate_rad_s;
        joints[i]->torque_out = out.joint_nm[i];
    }
    c->foot_motor_L.last_motor_mode = c->foot_motor_L.motor_mode;
    c->foot_motor_R.last_motor_mode = c->foot_motor_R.motor_mode;
    c->foot_motor_L.motor_mode = c->foot_motor_R.motor_mode = mode;
    c->foot_motor_L.torque_out = out.left_wheel_nm;
    c->foot_motor_R.torque_out = out.right_wheel_nm;
}

/* 板上和主机回放共用此入口。全周期无总线访问或等待。 */
void chassis_step(chassis_move_t *c, float dt_s, uint8_t mit_mask, uint8_t link_fresh)
{
    const chassis_parameters_t *params = chassis_tuning_sample();
    c->reference = (chassis_reference_t){0};
    chassis_mode_update(&c->mode, &c->flag_info, &c->command, &c->chassis_posture_info, c->cycle_ms);
    plan_targets(c, params, dt_s);

    const chassis_recovery_frame_t recovery_frame = {
        .posture = &c->chassis_posture_info,
        .command = &c->command,
        .previous_balance_rad = chassis_control_get_leg_angle_reference(),
        .mode = &c->mode,
        .reference = &c->reference,
        .pid = &c->controllers,
        .torque = &c->torque_info,
        .swing = &c->swing,
    };
    chassis_recovery_update(&recovery_frame, dt_s, mit_mask);
    chassis_reference_commit(&c->reference, &c->chassis_posture_info, link_fresh);
    calculate_outputs(c, &recovery_frame, params, dt_s);
}
