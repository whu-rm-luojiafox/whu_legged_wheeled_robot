#include "chassis_types.h"
#include "chassis_mode.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

static uint8_t motors_enabled;
fp32 IDEAL_PREPARING_STAND_JUMPING_ANGLE = 0.174532f; //0.0872f;

static void select_operating_mode(chassis_move_t *c)
{
    uint8_t enabled = c->chassis_data_->chassis_mode != CHASSIS_MODE_OFF &&
                      c->chassis_data_->chassis_mode != CHASSIS_MODE_DEBUG;
    if (enabled && !motors_enabled)
    {
        CAN_clear_dm_error();
        for (uint8_t id = 1; id <= 4; ++id)
            CAN_dm_enable(id);
    }
    motors_enabled = enabled;
    c->mode.chassis_mode = enabled ? ENABLE_CHASSIS : DISABLE_CHASSIS;
    chassis_motor_mode_e motor_mode = enabled ? MOTOR_FORCE : MOTOR_NO_FORCE;
    c->joint_motor_1.motor_mode = c->joint_motor_2.motor_mode = motor_mode;
    c->joint_motor_3.motor_mode = c->joint_motor_4.motor_mode = motor_mode;
    c->foot_motor_L.motor_mode = c->foot_motor_R.motor_mode = motor_mode;

    if (c->mode.chassis_balancing_mode != BALANCING_READY)
        c->mode.sport_mode = NONE;
    else if ((c->mode.sport_mode == JUMPING_MODE && c->mode.jumping_stage != FINISHED) ||
             c->chassis_data_->jump_flag)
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
        chassis->chassis_posture_info.yaw_angle_sett = chassis->chassis_posture_info.yaw_angle_total;
    }
}

/* 跳跃进入、退出和阶段推进互斥，每个周期最多推进一次。 */
static void update_jump_stage(chassis_move_t *chassis)
{
    if (chassis->mode.sport_mode == JUMPING_MODE && chassis->mode.last_sport_mode != JUMPING_MODE)
    {
        chassis->mode.jumping_mode = STANDING_JUMP;
        chassis->mode.jumping_stage = READY_TO_JUMP;
        chassis->flag_info.jump_prepare_complete = 0;
    }
    else if (chassis->mode.sport_mode != JUMPING_MODE)
    {
        chassis->mode.jumping_mode = NOT_DEFINE;
        chassis->mode.jumping_stage = FINISHED;
    }
    else if (chassis->mode.jumping_mode == STANDING_JUMP)
    {
        // 站立跳跃状态机
        switch (chassis->mode.jumping_stage)
        {
        case READY_TO_JUMP:
            // 进入准备阶段
            chassis->mode.jumping_stage = PREPARING_STAND_JUMPING;
            chassis->flag_info.jump_prepare_timer = xTaskGetTickCount();
            break;

        case PREPARING_STAND_JUMPING:
            chassis->flag_info.jump_prepare_complete = 1;
            chassis->mode.jumping_stage = EXTENDING_LEGS;
            chassis->flag_info.jump_extend_timer = xTaskGetTickCount();
            break;

        case EXTENDING_LEGS:
            // 腿伸长阶段
            if (chassis->chassis_posture_info.chassis_posture_L.leg_length >= 0.34f &&
                chassis->chassis_posture_info.chassis_posture_R.leg_length >= 0.34f &&
                (xTaskGetTickCount() - chassis->flag_info.jump_extend_timer) > pdMS_TO_TICKS(50))
            {
                chassis->mode.jumping_stage = CONSTACTING_LEGS_2;
                chassis->flag_info.jump_contact_timer = xTaskGetTickCount();
            }
            else if ((xTaskGetTickCount() - chassis->flag_info.jump_extend_timer) > pdMS_TO_TICKS(500))
            {
                // 伸腿超时，认为失败
                chassis->mode.jumping_stage = FINISHED;
                chassis->mode.sport_mode = NORMAL_MOVING_MODE;
            }
            break;

        case CONSTACTING_LEGS_2:
            // 再次收缩腿准备落地
            if (chassis->chassis_posture_info.chassis_posture_L.leg_length <= 0.11f &&
                chassis->chassis_posture_info.chassis_posture_R.leg_length <= 0.11f)
            {
                chassis->mode.jumping_stage = PREPARING_LANDING;
            }
            else if ((xTaskGetTickCount() - chassis->flag_info.jump_contact_timer) > pdMS_TO_TICKS(300))
            {
                // 收缩超时，强制进入落地准备
                chassis->mode.jumping_stage = PREPARING_LANDING;
            }
            break;

        case PREPARING_LANDING:
            // 等待落地检测
            if (chassis->flag_info.suspend_flag_R == ON_GROUND &&
                chassis->flag_info.suspend_flag_L == ON_GROUND &&
                (xTaskGetTickCount() - chassis->flag_info.jump_contact_timer) > pdMS_TO_TICKS(500))
            {
                chassis->mode.jumping_stage = FINISHED;
            }
            // 落地超时保护
            else if ((xTaskGetTickCount() - chassis->flag_info.jump_contact_timer) > pdMS_TO_TICKS(2000))
            {
                chassis->mode.jumping_stage = FINISHED;
            }
            break;

        case CONSTACTING_LEGS:
            break;

        case FINISHED:
            // 跳跃完成，重置状态
            chassis->mode.jumping_stage = READY_TO_JUMP;
            chassis->mode.sport_mode = NORMAL_MOVING_MODE;
            chassis->flag_info.jump_prepare_complete = 0;
            break;
        }
    }
    else
    {
        chassis->mode.jumping_stage = FINISHED;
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

void chassis_mode_update(chassis_move_t *c)
{
    save_previous_mode(c);
    select_operating_mode(c);
    update_balance_transition(c);
    update_jump_stage(c);
    c->mode.chassis_high_mode = NORMAL_MODE;
}

void chassis_mode_set_targets(chassis_move_t *c)
{
    chassis_leg_posture_t *left = &c->chassis_posture_info.chassis_posture_L;
    chassis_leg_posture_t *right = &c->chassis_posture_info.chassis_posture_R;
    float angle =
        c->mode.jumping_stage == PREPARING_STAND_JUMPING ? IDEAL_PREPARING_STAND_JUMPING_ANGLE : 0.0f;
    left->leg_angle_set = right->leg_angle_set = angle;

    if (c->mode.sport_mode == JUMPING_MODE)
    {
        float length = c->chassis_posture_info.ideal_high;
        switch (c->mode.jumping_stage)
        {
        case PREPARING_STAND_JUMPING:
            length = 0.13f;
            break;
        case EXTENDING_LEGS:
            length = 0.34f;
            break;
        case CONSTACTING_LEGS_2:
            length = 0.10f;
            break;
        case PREPARING_LANDING:
            length = 0.15f;
            break;
        default:
            break;
        }
        left->leg_length_set = right->leg_length_set = length;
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
           !chassis_recovery_is_active() && !chassis->chassis_data_->climb_flag &&
           !chassis->chassis_data_->recovery_flag;
}
