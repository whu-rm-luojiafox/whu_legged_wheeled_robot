#include "chassis_types.h"
#include "chassis_mode.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_jump_config.h"

static void select_operating_mode(chassis_move_t *c)
{
    uint8_t enabled =
        c->command.chassis_mode != CHASSIS_MODE_OFF && c->command.chassis_mode != CHASSIS_MODE_DEBUG;
    c->mode.chassis_mode = enabled ? ENABLE_CHASSIS : DISABLE_CHASSIS;
    chassis_motor_mode_e motor_mode = enabled ? MOTOR_FORCE : MOTOR_NO_FORCE;
    c->joint_motor_1.motor_mode = c->joint_motor_2.motor_mode = motor_mode;
    c->joint_motor_3.motor_mode = c->joint_motor_4.motor_mode = motor_mode;
    c->foot_motor_L.motor_mode = c->foot_motor_R.motor_mode = motor_mode;

    if (c->mode.chassis_balancing_mode != BALANCING_READY)
        c->mode.sport_mode = NONE;
    else if ((c->mode.sport_mode == JUMPING_MODE && c->mode.jumping_stage != FINISHED) ||
             c->command.jump_flag)
        c->mode.sport_mode = JUMPING_MODE;
    else
        c->mode.sport_mode = NORMAL_MOVING_MODE;
}

static void update_balance_transition(chassis_move_t *chassis)
{
    /* 使能沿锁存当前航向，后续起立阶段由恢复模块推进。 */
    if (chassis->mode.chassis_mode == DISABLE_CHASSIS)
        chassis->mode.chassis_balancing_mode = NO_FORCE;
    else if (chassis->mode.last_chassis_mode == DISABLE_CHASSIS)
    {
        chassis->mode.chassis_balancing_mode = FOOT_LAUNCHING;
        chassis->reference.yaw_rad = chassis->chassis_posture_info.yaw_angle_total;
    }
}

/* 跳跃进入、退出和阶段推进互斥，每个周期最多推进一次。 */
static void update_jump_stage(chassis_move_t *chassis, uint32_t now)
{
    chassis_mode_state_t *mode = &chassis->mode;
    flag_info_t *flags = &chassis->flag_info;
    const chassis_posture_info_t *posture = &chassis->chassis_posture_info;
    if (mode->sport_mode != JUMPING_MODE)
    {
        mode->jumping_mode = NOT_DEFINE;
        mode->jumping_stage = FINISHED;
        return;
    }
    if (mode->last_sport_mode != JUMPING_MODE)
    {
        mode->jumping_mode = STANDING_JUMP;
        mode->jumping_stage = READY_TO_JUMP;
        flags->jump_prepare_complete = 0;
        return;
    }
    if (mode->jumping_mode != STANDING_JUMP)
    {
        mode->jumping_stage = FINISHED;
        return;
    }

    const float left = posture->chassis_posture_L.leg_length;
    const float right = posture->chassis_posture_R.leg_length;
    const uint32_t extend_ms = now - flags->jump_extend_timer;
    const uint32_t contact_ms = now - flags->jump_contact_timer;
    switch (mode->jumping_stage)
    {
    case READY_TO_JUMP:
        mode->jumping_stage = PREPARING_STAND_JUMPING;
        flags->jump_prepare_timer = now;
        break;
    case PREPARING_STAND_JUMPING:
        flags->jump_prepare_complete = 1;
        mode->jumping_stage = EXTENDING_LEGS;
        flags->jump_extend_timer = now;
        break;
    case EXTENDING_LEGS:
        if (left >= JUMP_EXTEND_M && right >= JUMP_EXTEND_M && extend_ms > JUMP_EXTEND_MIN_MS)
        {
            mode->jumping_stage = CONSTACTING_LEGS_2;
            flags->jump_contact_timer = now;
        }
        else if (extend_ms > JUMP_EXTEND_TIMEOUT_MS)
        {
            mode->jumping_stage = FINISHED;
            mode->sport_mode = NORMAL_MOVING_MODE;
        }
        break;
    case CONSTACTING_LEGS_2:
        if ((left <= JUMP_RETRACT_READY_M && right <= JUMP_RETRACT_READY_M) ||
            contact_ms > JUMP_RETRACT_TIMEOUT_MS)
            mode->jumping_stage = PREPARING_LANDING;
        break;
    case PREPARING_LANDING:
        if ((flags->suspend_flag_R == ON_GROUND && flags->suspend_flag_L == ON_GROUND &&
             contact_ms > JUMP_LAND_MIN_MS) ||
            contact_ms > JUMP_LAND_TIMEOUT_MS)
            mode->jumping_stage = FINISHED;
        break;
    case FINISHED:
        mode->jumping_stage = READY_TO_JUMP;
        mode->sport_mode = NORMAL_MOVING_MODE;
        flags->jump_prepare_complete = 0;
        break;
    case CONSTACTING_LEGS:
        break;
    }
}

void chassis_mode_init(chassis_move_t *c)
{
    c->mode.chassis_mode = c->mode.last_chassis_mode = DISABLE_CHASSIS;
    c->mode.chassis_balancing_mode = c->mode.last_chassis_balancing_mode = NO_FORCE;
    c->mode.sport_mode = c->mode.last_sport_mode = NORMAL_MOVING_MODE;
    c->joint_motor_1.motor_mode = c->joint_motor_1.last_motor_mode = MOTOR_NO_FORCE;
    c->joint_motor_2.motor_mode = c->joint_motor_2.last_motor_mode = MOTOR_NO_FORCE;
    c->joint_motor_3.motor_mode = c->joint_motor_3.last_motor_mode = MOTOR_NO_FORCE;
    c->joint_motor_4.motor_mode = c->joint_motor_4.last_motor_mode = MOTOR_NO_FORCE;
    c->foot_motor_L.motor_mode = c->foot_motor_L.last_motor_mode = MOTOR_NO_FORCE;
    c->foot_motor_R.motor_mode = c->foot_motor_R.last_motor_mode = MOTOR_NO_FORCE;
}

static void save_previous_mode(chassis_move_t *c)
{
    c->mode.last_chassis_mode = c->mode.chassis_mode;
    c->mode.last_chassis_balancing_mode = c->mode.chassis_balancing_mode;
    c->mode.last_sport_mode = c->mode.sport_mode;
    c->mode.last_jumping_mode = c->mode.jumping_mode;
    c->mode.last_jumping_stage = c->mode.jumping_stage;
    c->mode.last_chassis_high_mode = c->mode.chassis_high_mode;

    c->flag_info.last_overpower_warning_flag = c->flag_info.overpower_warning_flag;

    c->joint_motor_1.last_motor_mode = c->joint_motor_1.motor_mode;
    c->joint_motor_2.last_motor_mode = c->joint_motor_2.motor_mode;
    c->joint_motor_3.last_motor_mode = c->joint_motor_3.motor_mode;
    c->joint_motor_4.last_motor_mode = c->joint_motor_4.motor_mode;
    c->foot_motor_L.last_motor_mode = c->foot_motor_L.motor_mode;
    c->foot_motor_R.last_motor_mode = c->foot_motor_R.motor_mode;
}

void chassis_mode_update(chassis_move_t *c, uint32_t now)
{
    save_previous_mode(c);
    select_operating_mode(c);
    update_balance_transition(c);
    update_jump_stage(c, now);
    c->mode.chassis_high_mode = NORMAL_MODE;
}

void chassis_mode_set_targets(const chassis_mode_state_t *mode, float prepare_rad, chassis_reference_t *ref)
{
    float angle = mode->jumping_stage == PREPARING_STAND_JUMPING ? prepare_rad : 0.0f;
    ref->left_rad = ref->right_rad = angle;

    if (mode->sport_mode == JUMPING_MODE)
    {
        float length = ref->height_m;
        switch (mode->jumping_stage)
        {
        case PREPARING_STAND_JUMPING:
            length = JUMP_PREPARE_M;
            break;
        case EXTENDING_LEGS:
            length = JUMP_EXTEND_M;
            break;
        case CONSTACTING_LEGS_2:
            length = JUMP_RETRACT_M;
            break;
        case PREPARING_LANDING:
            length = JUMP_LAND_M;
            break;
        default:
            break;
        }
        chassis_set_lengths(ref, length, length, REF_JUMP);
    }
}

uint8_t chassis_is_enabled_on_ground(const chassis_move_t *chassis)
{
    return chassis->mode.chassis_mode == ENABLE_CHASSIS && chassis->flag_info.suspend_flag_L == ON_GROUND &&
           chassis->flag_info.suspend_flag_R == ON_GROUND;
}

uint8_t chassis_is_balancing_on_ground(const chassis_move_t *chassis)
{
    return chassis_is_enabled_on_ground(chassis) && chassis->mode.chassis_balancing_mode == BALANCING_READY &&
           chassis->mode.sport_mode == NORMAL_MOVING_MODE && chassis_climb_get_state() == CLIMB_IDLE &&
           !chassis_recovery_is_active() && !chassis->command.climb_flag && !chassis->command.recovery_flag;
}
