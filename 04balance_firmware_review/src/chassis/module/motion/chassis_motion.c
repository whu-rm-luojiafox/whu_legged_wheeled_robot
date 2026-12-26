#include "chassis_motion.h"
#include "chassis_config.h"
#include "chassis_position_config.h"
#include "user_lib.h"
#include <math.h>

static void reset_translation(chassis_motion_state_t *state)
{
    state->direction = 0;
    state->move_deg = 0.0f;
    state->speed_m_s = 0.0f;
}

void chassis_motion_reset(chassis_motion_state_t *state)
{
    reset_translation(state);
    *state->follow = (chassis_follow_t){0};
    *state->position = (chassis_position_t){0};
    *state->collision = (chassis_collision_t){0};
}

static float translation_speed(chassis_motion_state_t *state, const chassis_behavior_input_t *in,
                               const chassis_motion_params_t *params)
{
    const chassis_command_t *cmd = in->command;
    if (in->mode->sport_mode == NONE || in->mode->chassis_mode != ENABLE_CHASSIS ||
        !in->both_ground || !in->link_fresh || !(in->dt_s > 0.0f && in->dt_s <= 0.05f))
    {
        reset_translation(state);
        return 0.0f;
    }
    const float magnitude = hypotf(cmd->vx_set, cmd->vy_set);
    float target = 0.0f;
    if (!in->manual_turn && magnitude > POSITION_COMMAND_DEADBAND_M_S)
    {
        /* 纯侧移附近保持当前正倒行分支。真正反向时先刹到零，再切换航向表示。 */
        if (!state->direction)
            state->direction = cmd->vx_set >= 0.0f ? 1 : -1;
        if (state->direction * cmd->vx_set >= -MOTION_REVERSE_RATIO * magnitude)
        {
            state->move_deg = atan2f(state->direction * cmd->vy_set,
                                     state->direction * cmd->vx_set) * 180.0f / PI;
            const float speed = fminf(magnitude, CHASSIS_VECTOR_LIMIT_M_S) * params->move_scale;
            const float scaled = fminf(speed, CHASSIS_SPEED_LIMIT_M_S) * params->translation_scale;
            target = state->direction * chassis_position_speed_request(
                fp32_constrain(scaled, 0.0f, CHASSIS_SPEED_LIMIT_M_S));
        }
    }
    const float limit = fabsf(target) < fabsf(state->speed_m_s) ? MOTION_BRAKE_M_S2 : MOTION_ACCEL_M_S2;
    const float step = limit * in->dt_s;
    state->speed_m_s += fp32_constrain(target - state->speed_m_s, -step, step);
    if (state->speed_m_s == 0.0f)
        reset_translation(state);
    return state->speed_m_s;
}

static void update_position(const chassis_motion_state_t *state, const chassis_behavior_input_t *in,
                            chassis_reference_t *ref)
{
    chassis_position_t *position = state->position;
    const uint8_t allowed = in->allow_hold && state->collision->state == COLLISION_IDLE &&
                            !in->manual_turn && ref->speed_m_s == 0.0f;
    /* 只缓存既有锁点。缺测期间不把它作为有效位置反馈交给控制器。 */
    if (allowed && position->locked && !in->odometry->sample_valid && in->dt_s > 0.0f &&
        position->missing_s + in->dt_s <= POSITION_MISSING_LIMIT_S)
    {
        position->missing_s += in->dt_s;
        chassis_set_position(ref, position->reference_m, 0u, REF_MOTION);
        return;
    }
    const uint8_t continuous = !position->missing_s ||
        fabsf(in->odometry->distance_m - position->reference_m) <= POSITION_BRAKE_ERROR_LIMIT_M;
    position->missing_s = 0.0f;
    const chassis_position_input_t input = {
        .allowed = allowed && continuous && in->odometry->sample_valid,
        .dt_s = in->dt_s,
        .command_speed_m_s = ref->speed_m_s,
        .measured_speed_m_s = in->odometry->speed_m_s,
        .distance_m = in->odometry->distance_m,
    };
    chassis_position_step(state->position, &input);
    chassis_set_position(ref, state->position->reference_m, state->position->locked, REF_MOTION);
}

static void update_heading(const chassis_motion_state_t *state, const chassis_behavior_input_t *in,
                           const chassis_motion_params_t *params, chassis_reference_t *ref)
{
    const chassis_command_t *cmd = in->command;
    const uint8_t collision = state->collision->state != COLLISION_IDLE;

    const uint8_t blockers = (!in->link_fresh ? FOLLOW_BLOCK_LINK : 0u) |
                             (in->link_fresh && cmd->auto_flag ? FOLLOW_BLOCK_AUTO : 0u) |
                             (!in->odometry->yaw_fresh ? FOLLOW_BLOCK_ENCODER : 0u) |
                             (collision ? FOLLOW_BLOCK_COLLISION : 0u);
    const chassis_follow_input_t input = {
        .dt_s = in->dt_s,
        .allowed =
            in->both_ground && in->mode->chassis_mode == ENABLE_CHASSIS && in->mode->sport_mode != NONE,
        .auto_inhibited = blockers != 0u,
        .relative_deg = in->relative_deg,
        .zero_deg = params->forward_deg,
        .move_deg = state->move_deg,
        .yaw_rad = in->posture->yaw_angle_total,
        .manual_rate_rad_s = cmd->wz_set,
        .kp_rad_s_per_deg = params->follow_kp,
        .rate_limit_rad_s = params->rate_limit_rad_s,
        .accel_rad_s2 = params->accel_rad_s2,
        .filter_s = params->filter_s,
    };
    chassis_follow_step(state->follow, &input);
    state->follow->blockers = blockers | (!input.allowed ? FOLLOW_BLOCK_MODE : 0u) |
                              (state->follow->manual_turning || state->follow->manual_stopping
                                   ? FOLLOW_BLOCK_MANUAL : 0u);
    ref->yaw_rad = collision ? state->collision->heading_rad : state->follow->angle_ref_rad;
    ref->yaw_rate_rad_s = state->follow->rate_ref_rad_s * params->yaw_scale;
    ref->yaw_owner = collision ? REF_COLLISION : REF_MOTION;
    ref->yaw_rate_owner = ref->yaw_lock_owner = REF_MOTION;
    ref->yaw_lock = !state->follow->heading_locked;
}

static void update_leg_targets(const chassis_behavior_input_t *in, chassis_reference_t *ref)
{
    const float height = fp32_constrain(in->command->high_set, CHASSIS_MIN_HEIGHT_M, CHASSIS_MAX_HEIGHT_M);
    float offset = 0.0f;
    if (in->any_ground)
    {
        const float roll = in->posture->roll_angle;
        offset = CHASSIS_ROLL_LEVER_M * arm_sin_f32(roll) / arm_cos_f32(roll);
    }
    /* 两侧使用相同的剩余行程，避免单侧限幅改变平均高度。 */
    const float travel = fminf(height - CHASSIS_MIN_HEIGHT_M, CHASSIS_MAX_HEIGHT_M - height);
    ref->roll_travel_limited = fabsf(offset) > travel;
    offset = fp32_constrain(offset, -travel, travel);
    ref->roll_rad = 0.0f;
    ref->height_m = height;
    ref->roll_owner = ref->height_owner = REF_MOTION;
    chassis_set_lengths(ref, height - offset, height + offset, REF_MOTION);
}

void chassis_motion_update(chassis_motion_state_t *state, const chassis_behavior_input_t *in,
                           const chassis_motion_params_t *params, chassis_reference_t *ref)
{
    chassis_behavior_input_t cycle = *in;
    cycle.manual_turn = chassis_manual_turn_requested(state->follow, in->command->wz_set) ||
                        state->follow->manual_turning || state->follow->manual_stopping;
    chassis_set_speed(ref, translation_speed(state, &cycle, params), REF_MOTION);
    /* 退离可以覆盖速度，停车和航向都需要读取覆盖后的目标。 */
    chassis_collision_update(state->collision, &cycle, ref);
    if (ref->speed_owner == REF_COLLISION)
        reset_translation(state);
    update_position(state, &cycle, ref);
    update_heading(state, in, params, ref);
    update_leg_targets(in, ref);
}
