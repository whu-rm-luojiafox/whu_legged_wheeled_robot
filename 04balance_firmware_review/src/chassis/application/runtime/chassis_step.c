#include "chassis_step.h"
#include "chassis_types.h"
#include "chassis_tuning.h"
#include "chassis_observer.h"
#include "chassis_mode.h"
#include "chassis_motion.h"
#include "chassis_position_config.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_recovery_config.h"
#include "chassis_control.h"
#include <math.h>

/* 保留既有波形符号。状态的组装与复位都在任务边界完成。 */
chassis_follow_t chassis_follow;
chassis_position_t chassis_position;
chassis_collision_t chassis_collision;
static chassis_motion_state_t motion = {
    .follow = &chassis_follow, .position = &chassis_position, .collision = &chassis_collision};

static void reset_outputs(chassis_move_t *c)
{
    c->reference = (chassis_reference_t){0};
    c->torque_info = (torque_info_t){0};
    c->mapping_info = (mapping_info_t){0};
    c->swing = (chassis_swing_t){0};
    chassis_motion_reset(&motion);
    chassis_climb_reset();
    chassis_recovery_reset();
    chassis_control_init(&c->controllers);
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

void chassis_step_init(chassis_move_t *c)
{
    chassis_mode_init(&c->mode);
    c->neutral_s = 0.0f;
    c->arm_blockers = 8u;
    c->motion_link = CHASSIS_MOTION_LINK_UNAVAILABLE;
    c->flag_info = (flag_info_t){0};
    c->health = (chassis_health_t){0};
    chassis_tuning_reset();
    reset_outputs(c);
}

/* 模式更新后取本拍的行为条件。普通锁位允许部分攀爬阶段，退离只允许常规平衡。 */
static void plan_targets(chassis_move_t *c, const chassis_parameters_t *params, float dt_s,
                         const chassis_command_t *cmd, uint8_t link_fresh)
{
    const uint8_t left = c->flag_info.suspend_flag_L == ON_GROUND;
    const uint8_t right = c->flag_info.suspend_flag_R == ON_GROUND;
    const chassis_behavior_input_t input = {
        .command = cmd,
        .mode = &c->mode,
        .posture = &c->chassis_posture_info,
        .odometry = &chassis_odometry,
        .relative_deg = c->gimbal_yaw_motor.relative_angle,
        .dt_s = dt_s,
        .now_ms = c->cycle_ms,
        .link_fresh = link_fresh,
        .both_ground = left && right,
        .any_ground = left || right,
        .balancing = chassis_is_balancing_on_ground(&c->mode, &c->flag_info, cmd),
        .allow_hold = chassis_is_enabled_on_ground(&c->mode, &c->flag_info) &&
                      c->mode.chassis_balancing_mode == BALANCING_READY &&
                      c->mode.sport_mode == NORMAL_MOVING_MODE && chassis_climb_allows_position_hold() &&
                      !chassis_recovery_is_active() && !cmd->recovery_flag && !c->health.wait_neutral,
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
static chassis_control_policy_t control_policy(const chassis_move_t *c, const chassis_command_t *cmd)
{
    const chassis_recovery_stage_e stage = chassis_recovery_stage();
    return (chassis_control_policy_t){
        .balance_scale = chassis_recovery_balance_scale(),
        .joint_limit_nm = chassis_recovery_joint_torque_limit(),
        .slew_nm_s = STARTUP_JOINT_TORQUE_SLEW_NM_S,
        .balancing = chassis_is_balancing_on_ground(&c->mode, &c->flag_info, cmd),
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
        .policy = control_policy(c, recovery_frame->command),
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

static uint8_t imu_valid(const chassis_posture_info_t *p)
{
    return chassis_odometry.imu_fresh &&
           isfinite(p->pitch_angle) && isfinite(p->roll_angle) && isfinite(p->yaw_angle_total) &&
           isfinite(p->pitch_gyro) && isfinite(p->roll_gyro) && isfinite(p->yaw_gyro) &&
           isfinite(p->x_accel) && isfinite(p->y_accel) && isfinite(p->z_accel);
}

static uint8_t neutral_command(const chassis_command_t *cmd)
{
    return fabsf(cmd->vx_set) <= POSITION_COMMAND_DEADBAND_M_S &&
           fabsf(cmd->vy_set) <= POSITION_COMMAND_DEADBAND_M_S &&
           fabsf(cmd->wz_set) < CHASSIS_RC_WZ_DEADLINE && !cmd->jump_flag && !cmd->climb_flag;
}

/* 未通过的 ON 请求必须先退回失能档。收到有效 OFF 前，默认零值不算确认。 */
static void update_mode(chassis_move_t *c, float dt_s, uint8_t valid, const chassis_command_t *cmd)
{
    const chassis_posture_info_t *p = &c->chassis_posture_info;
    const uint8_t off = cmd->chassis_mode == CHASSIS_MODE_OFF || cmd->chassis_mode == CHASSIS_MODE_DEBUG;
    const uint8_t on = cmd->chassis_mode == CHASSIS_MOVE_ON;
    const chassis_command_t disabled = {0};
    if (c->mode.chassis_mode != ENABLE_CHASSIS || !on)
    {
        const float g2 = p->x_accel * p->x_accel + p->y_accel * p->y_accel + p->z_accel * p->z_accel;
        const uint8_t stable = valid && !c->health.wait_neutral &&
                               (!off || !(c->health.faults & FEEDBACK_JOINT)) &&
                               dt_s > 0.0f && dt_s <= 0.05f && g2 >= 8.0f * 8.0f &&
                               g2 <= 12.0f * 12.0f && fabsf(p->pitch_gyro) < CHASSIS_ARM_MAX_GYRO_RAD_S &&
                               fabsf(p->roll_gyro) < CHASSIS_ARM_MAX_GYRO_RAD_S &&
                               fabsf(p->yaw_gyro) < CHASSIS_ARM_MAX_GYRO_RAD_S &&
                               fabsf(c->foot_motor_L.speed) <= CHASSIS_ARM_MAX_WHEEL_M_S &&
                               fabsf(c->foot_motor_R.speed) <= CHASSIS_ARM_MAX_WHEEL_M_S;
        const uint8_t link_blocker =
            c->motion_link == CHASSIS_MOTION_LINK_READY ? 0u :
            c->motion_link == CHASSIS_MOTION_LINK_OPERATOR_INHIBITED ? 16u : 1u;
        c->arm_blockers = link_blocker | (!stable ? 2u : 0u) |
                          (!neutral_command(cmd) || cmd->recovery_flag || (!on && !off) ? 4u : 0u);
        if (c->arm_blockers)
            c->neutral_s = 0.0f;
        else if (off)
            c->neutral_s = fminf(CHASSIS_ARM_NEUTRAL_S, c->neutral_s + dt_s);
        if (c->neutral_s < CHASSIS_ARM_NEUTRAL_S)
            c->arm_blockers |= 8u;
        if (!on || c->arm_blockers)
            cmd = &disabled;
        if (!off)
            c->neutral_s = 0.0f;
    }
    chassis_mode_update(&c->mode, &c->flag_info, cmd, p, c->cycle_ms);
}

/* 只在已交给平衡控制后要求 MIT 握手完成。启动/摆腿仍使用恢复机的同步和超时。 */
static uint8_t update_health(chassis_move_t *c, float dt_s, uint8_t mit_mask)
{
    chassis_health_t *h = &c->health;
    const uint8_t running = c->mode.chassis_mode == ENABLE_CHASSIS &&
                            c->mode.chassis_balancing_mode == BALANCING_READY &&
                            chassis_recovery_stage() == REC_IDLE;
    h->faults = (!imu_valid(&c->chassis_posture_info) ? FEEDBACK_IMU : 0u) |
                (chassis_joint_status.fresh_mask != 0x0fu ? FEEDBACK_JOINT : 0u) |
                (!chassis_odometry.wheels_fresh ? FEEDBACK_WHEEL : 0u) |
                (!(dt_s > 0.0f && dt_s <= 0.05f) ? FEEDBACK_PERIOD : 0u) |
                (running && mit_mask != chassis_joint_status.fresh_mask ? FEEDBACK_DRIVE : 0u);
    if (running && h->faults)
    {
        /* 仅普通平衡的轮速失效可保留姿态支撑。其余关键反馈丢失时沿用失能输出。 */
        if (h->faults != FEEDBACK_WHEEL || c->mode.sport_mode == JUMPING_MODE ||
            chassis_climb_get_state() != CLIMB_IDLE)
        {
            h->last_trip = h->faults;
            ++h->trips;
            h->wait_neutral = 0u;
            h->neutral_s = 0.0f;
            c->neutral_s = 0.0f;
            c->arm_blockers = 2u | 8u;
            chassis_mode_init(&c->mode);
            reset_outputs(c);
            chassis_reference_commit(&c->reference, &c->chassis_posture_info, 0u);
            return 0u;
        }
        h->wait_neutral = 1u;
    }
    if (h->wait_neutral)
    {
        const uint8_t neutral = !h->faults && c->motion_link == CHASSIS_MOTION_LINK_READY &&
                                neutral_command(&c->command) && !c->command.recovery_flag;
        h->neutral_s = neutral ? h->neutral_s + dt_s : 0.0f;
        if (h->neutral_s >= CHASSIS_ARM_NEUTRAL_S)
        {
            h->neutral_s = 0.0f;
            h->wait_neutral = 0u;
        }
    }
    return 1u;
}

/* 板上和主机回放共用此入口。全周期无总线访问或等待。 */
void chassis_step(chassis_move_t *c, float dt_s, uint8_t mit_mask, chassis_motion_link_e motion_link)
{
    const chassis_parameters_t *params = chassis_tuning_sample();
    c->reference = (chassis_reference_t){0};
    c->motion_link = motion_link;
    if (!update_health(c, dt_s, mit_mask))
        return;
    const uint8_t link_fresh = motion_link == CHASSIS_MOTION_LINK_READY && !c->health.wait_neutral;
    const uint8_t valid = !(c->health.faults & (FEEDBACK_IMU | FEEDBACK_WHEEL | FEEDBACK_PERIOD));
    const chassis_command_t hold = {.high_set = c->command.high_set,
                                    .chassis_mode = c->command.chassis_mode, .auto_flag = 1u};
    const chassis_command_t *cmd = link_fresh ? &c->command : &hold;
    update_mode(c, dt_s, valid, cmd);
    plan_targets(c, params, dt_s, cmd, link_fresh);

    const chassis_recovery_frame_t recovery_frame = {
        .posture = &c->chassis_posture_info,
        .command = cmd,
        .previous_balance_rad = chassis_control_get_leg_angle_reference(),
        .startup_inhibited = !valid || (chassis_recovery_stage() != REC_BLEND && !link_fresh),
        .motion_requested = !neutral_command(cmd),
        .joints_fresh = chassis_joint_status.fresh_mask == 0x0fu,
        .mode = &c->mode,
        .reference = &c->reference,
        .pid = &c->controllers,
        .torque = &c->torque_info,
        .swing = &c->swing,
    };
    chassis_recovery_update(&recovery_frame, dt_s, mit_mask);
    chassis_reference_commit(&c->reference, &c->chassis_posture_info, link_fresh);
    if (c->health.wait_neutral && motion_link == CHASSIS_MOTION_LINK_READY)
        c->reference.speed_owner = c->reference.yaw_rate_owner = REF_SENSOR_HOLD;
    calculate_outputs(c, &recovery_frame, params, dt_s);
}
