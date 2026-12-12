#include "chassis_config.h"
#include "chassis_climb.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "chassis_climb_config.h"

typedef struct
{
    climb_state_e state;

    uint32_t stateTick;
    uint32_t conditionTick;

    fp32 normalLegLength;
    fp32 motionStartLength;
    fp32 abortHoldLength;

    fp32 lastLengthSetL;
    fp32 lastLengthSetR;
    fp32 returnStartLengthL;
    fp32 returnStartLengthR;
    bool lengthTargetValid;

    bool riserDetected;
    bool lastCommand;
} ClimbContext;

/*
 * 模块内部保存状态，因此 chassis_task 不需要调用初始化函数。
 * 初次必须先看到 climb_flag 释放，才接受下一次上升沿。
 */
ClimbContext climbContext = {.state = CLIMB_IDLE,
                             .normalLegLength = CLIMB_DEFAULT_LENGTH_M,
                             .motionStartLength = CLIMB_DEFAULT_LENGTH_M,
                             .abortHoldLength = CLIMB_DEFAULT_LENGTH_M,
                             .lastCommand = true};

static fp32 climb_clamp(fp32 value, fp32 minimum, fp32 maximum)
{
    if (value < minimum)
        return minimum;

    if (value > maximum)
        return maximum;

    return value;
}

static bool climb_time_passed(uint32_t now, uint32_t start, uint32_t duration_ms)
{
    return start != 0u && now - start >= duration_ms;
}

static bool climb_condition_hold(ClimbContext *ctx, bool condition, uint32_t now, uint32_t duration_ms)
{
    if (!condition)
    {
        ctx->conditionTick = 0u;
        return false;
    }

    if (ctx->conditionTick == 0u)
        ctx->conditionTick = now;

    return climb_time_passed(now, ctx->conditionTick, duration_ms);
}

static void climb_enter_state(ClimbContext *ctx, climb_state_e state, uint32_t now)
{
    ctx->state = state;
    ctx->stateTick = now;
    ctx->conditionTick = 0u;
}

static void climb_reset(ClimbContext *ctx)
{
    ctx->state = CLIMB_IDLE;
    ctx->stateTick = 0u;
    ctx->conditionTick = 0u;

    ctx->riserDetected = false;
    ctx->lengthTargetValid = false;

    /*
     * Do not overwrite lastCommand here. It continuously tracks the real
     * command level, so a flag stuck high cannot retrigger after completion.
     * A new climb requires a genuine 0 -> 1 edge.
     */
}

static void climb_enter_abort(ClimbContext *ctx, const chassis_posture_info_t *posture, uint32_t now)
{
    ctx->abortHoldLength =
        0.5f * (posture->chassis_posture_L.leg_length + posture->chassis_posture_R.leg_length);

    if (!isfinite(ctx->abortHoldLength))
        ctx->abortHoldLength = ctx->normalLegLength;

    climb_enter_state(ctx, CLIMB_ABORT, now);
}

/*
 * 攀爬过程中关闭普通位置锁，避免旧的位置目标阻止机器人向前。
 */
static void climb_release_position_lock(chassis_reference_t *ref, float distance_m)
{
    ref->lock = 0u;
    ref->lock_state = 0u;

    ref->distance_m = distance_m;
}

/* 同步保存左右目标，供退出时连续交接。 */
static void climb_set_leg_targets(ClimbContext *ctx, chassis_reference_t *ref, fp32 left, fp32 right)
{
    chassis_set_lengths(ref, left, right, REF_CLIMB);

    ctx->lastLengthSetL = left;
    ctx->lastLengthSetR = right;
    ctx->lengthTargetValid = true;
}

static void climb_set_leg_length(ClimbContext *ctx, chassis_reference_t *ref, fp32 length)
{
    climb_set_leg_targets(ctx, ref, length, length);
}

static void climb_enter_return(ClimbContext *ctx, const chassis_posture_info_t *posture,
                               chassis_reference_t *ref, uint32_t now)
{
    /* 从上次攀爬目标开始交接，避免本拍普通目标或实测值让 PID 误差突变。 */
    ctx->returnStartLengthL =
        ctx->lengthTargetValid ? ctx->lastLengthSetL : posture->chassis_posture_L.leg_length;
    ctx->returnStartLengthR =
        ctx->lengthTargetValid ? ctx->lastLengthSetR : posture->chassis_posture_R.leg_length;
    if (!isfinite(ctx->returnStartLengthL) || ctx->returnStartLengthL <= 0.0f)
        ctx->returnStartLengthL = ctx->normalLegLength;
    if (!isfinite(ctx->returnStartLengthR) || ctx->returnStartLengthR <= 0.0f)
        ctx->returnStartLengthR = ctx->normalLegLength;
    climb_enter_state(ctx, CLIMB_RETURN_NORMAL, now);
    climb_set_leg_targets(ctx, ref, ctx->returnStartLengthL, ctx->returnStartLengthR);
}

/*
 * 在两个腿长之间使用三次平滑曲线插值。
 * 起点和终点的一阶导数均为0，避免目标腿长突然改变。
 */
static fp32 climb_smooth_length(fp32 start_length, fp32 target_length, uint32_t now, uint32_t start_tick,
                                uint32_t duration_ms)
{
    fp32 progress;
    fp32 smooth;

    progress = (fp32)(now - start_tick) / (fp32)duration_ms;

    progress = climb_clamp(progress, 0.0f, 1.0f);
    smooth = progress * progress * (3.0f - 2.0f * progress);

    return start_length + (target_length - start_length) * smooth;
}

climb_state_e chassis_climb_get_state(void)
{
    return climbContext.state;
}

uint8_t chassis_climb_allows_position_hold(void)
{
    return climbContext.state == CLIMB_IDLE || climbContext.state == CLIMB_READY ||
           climbContext.state == CLIMB_EXTEND || climbContext.state == CLIMB_RETURN_NORMAL;
}

uint8_t chassis_climb_is_length_only(void)
{
    return climbContext.state == CLIMB_PULL_UP || climbContext.state == CLIMB_WHEEL_CONFIRM;
}

void chassis_climb_update(const chassis_behavior_input_t *input, chassis_reference_t *ref)
{
    ClimbContext *ctx = &climbContext;
    const uint32_t now = input->now_ms;
    const chassis_posture_info_t *posture = input->posture;
    const chassis_leg_posture_t *left = &posture->chassis_posture_L;
    const chassis_leg_posture_t *right = &posture->chassis_posture_R;

    const bool command = input->command->climb_flag == 1u;
    const bool command_pressed = command && !ctx->lastCommand;
    float normal_left = ref->left_m;
    float normal_right = ref->right_m;
    ctx->lastCommand = command;

    if (command_pressed && ctx->state != CLIMB_IDLE && ctx->state != CLIMB_ABORT &&
        ctx->state != CLIMB_RETURN_NORMAL)
        climb_enter_return(ctx, posture, ref, now);

    const float requested_speed = ref->speed_m_s;
    const float approach_speed =
        climb_clamp(requested_speed, -CLIMB_APPROACH_SPEED_MAX, CLIMB_APPROACH_SPEED_MAX);
    const float leg_length = 0.5f * (left->leg_length + right->leg_length);

    const bool posture_ready = fabsf(posture->pitch_angle) < CLIMB_READY_PITCH_RAD &&
                               fabsf(posture->roll_angle) < CLIMB_READY_ROLL_RAD;

    const bool legs_extended = left->leg_length >= CLIMB_HIGH_LENGTH_M - CLIMB_EXTEND_LENGTH_ERROR_M &&
                               right->leg_length >= CLIMB_HIGH_LENGTH_M - CLIMB_EXTEND_LENGTH_ERROR_M;

    const bool legs_pulled_up = fabsf(left->leg_length - CLIMB_PULL_LENGTH_M) < CLIMB_LENGTH_ERROR_M &&
                                fabsf(right->leg_length - CLIMB_PULL_LENGTH_M) < CLIMB_LENGTH_ERROR_M;

    const bool legs_at_normal_height =
        fabsf(left->leg_length - ctx->normalLegLength) < CLIMB_LENGTH_ERROR_M &&
        fabsf(right->leg_length - ctx->normalLegLength) < CLIMB_LENGTH_ERROR_M;

    const bool hit_riser =
        ctx->state == CLIMB_APPROACH && requested_speed > 0.0f && posture->pitch_angle > CLIMB_HIT_PITCH_RAD;

    const bool standing_stable = legs_at_normal_height && input->both_ground && posture_ready &&
                                 fabsf(posture->pitch_gyro) < CLIMB_PITCH_GYRO_STABLE;

    if (ctx->state != CLIMB_IDLE && ctx->state != CLIMB_FINISHED && ctx->state != CLIMB_ABORT)
    {
        bool sensor_invalid =
            !isfinite(posture->pitch_angle) || !isfinite(posture->roll_angle) || !isfinite(leg_length);

        bool dangerous_posture = fabsf(posture->pitch_angle) > CLIMB_ABORT_PITCH_RAD ||
                                 fabsf(posture->roll_angle) > CLIMB_ABORT_ROLL_RAD;

        bool mode_conflict = input->mode->chassis_mode != ENABLE_CHASSIS ||
                             input->mode->sport_mode == JUMPING_MODE || input->command->recovery_flag == 1u;

        if (sensor_invalid || dangerous_posture || mode_conflict)
        {
            climb_enter_abort(ctx, posture, now);
        }
    }

    switch (ctx->state)
    {
    case CLIMB_IDLE:

        if (!command_pressed)
            return;

        ctx->normalLegLength = ref->height_m;

        if (!isfinite(ctx->normalLegLength))
            ctx->normalLegLength = CLIMB_DEFAULT_LENGTH_M;

        ctx->normalLegLength = climb_clamp(ctx->normalLegLength, CHASSIS_MIN_HEIGHT_M, CLIMB_HIGH_LENGTH_M);

        climb_set_leg_targets(ctx, ref, normal_left, normal_right);
        chassis_set_speed(ref, approach_speed, REF_CLIMB);

        ctx->riserDetected = false;

        climb_enter_state(ctx, CLIMB_READY, now);
        break;

    case CLIMB_READY:
    {
        bool ready = input->mode->chassis_mode == ENABLE_CHASSIS &&
                     input->mode->chassis_balancing_mode == BALANCING_READY &&
                     input->mode->sport_mode == NORMAL_MOVING_MODE;

        climb_set_leg_targets(ctx, ref, normal_left, normal_right);
        chassis_set_speed(ref, approach_speed, REF_CLIMB);

        if (climb_condition_hold(ctx, ready, now, CLIMB_READY_STABLE_MS))
        {
            ctx->motionStartLength = leg_length;
            climb_enter_state(ctx, CLIMB_EXTEND, now);
        }
        else if (now - ctx->stateTick >= CLIMB_READY_TIMEOUT_MS)
        {
            climb_enter_return(ctx, posture, ref, now);
        }

        break;
    }

    case CLIMB_EXTEND:

        chassis_set_speed(ref, approach_speed, REF_CLIMB);

        climb_set_leg_length(ctx, ref,
                             climb_smooth_length(ctx->motionStartLength, CLIMB_HIGH_LENGTH_M, now,
                                                 ctx->stateTick, CLIMB_EXTEND_TIME_MS));

        if (climb_condition_hold(ctx, now - ctx->stateTick >= CLIMB_EXTEND_TIME_MS && legs_extended, now,
                                 CLIMB_EXTEND_STABLE_MS))
        {
            climb_enter_state(ctx, CLIMB_APPROACH, now);
        }
        else if (now - ctx->stateTick >= CLIMB_EXTEND_TIMEOUT_MS)
        {
            climb_enter_return(ctx, posture, ref, now);
        }

        break;

    case CLIMB_APPROACH:

        climb_set_leg_length(ctx, ref, CLIMB_HIGH_LENGTH_M);

        chassis_set_speed(ref, approach_speed, REF_CLIMB);

        if (climb_condition_hold(ctx, hit_riser, now, CLIMB_HIT_CONFIRM_MS))
        {
            ctx->riserDetected = true;
            ctx->motionStartLength = leg_length;
            chassis_set_speed(ref, 0.0f, REF_CLIMB);
            /* 本周期立即切换收腿输出策略，从实测腿长开始平滑收缩。 */
            climb_enter_state(ctx, CLIMB_PULL_UP, now);
            climb_set_leg_length(ctx, ref, ctx->motionStartLength);
        }

        break;

    case CLIMB_PULL_UP:
    {
        chassis_set_speed(ref, 0.0f, REF_CLIMB);

        const float length_set = climb_smooth_length(ctx->motionStartLength, CLIMB_PULL_LENGTH_M, now,
                                                     ctx->stateTick, CLIMB_PULL_TIME_MS);
        climb_set_leg_length(ctx, ref, length_set);

        /* 收腿到位的确认与轨迹并行，不再串行等待机身静止。
             * 轨迹完成后直接恢复平衡并起立；俯仰/横滚异常仍由全局保护中止。 */
        bool pulled_stable = climb_condition_hold(ctx, legs_pulled_up, now, CLIMB_PULL_STABLE_MS);
        if (now - ctx->stateTick >= CLIMB_PULL_TIME_MS && pulled_stable)
        {
            /* 延续本周期目标，避免从实测腿长重置 PID 误差造成切换冲击。 */
            ctx->motionStartLength = length_set;
            climb_enter_state(ctx, CLIMB_STAND_UP, now);
        }
        else if (now - ctx->stateTick >= CLIMB_PULL_TIMEOUT_MS)
        {
            climb_enter_return(ctx, posture, ref, now);
        }

        break;
    }

    case CLIMB_WHEEL_CONFIRM:
        /* 保留旧状态编号供历史波形使用，恢复到此状态时也不额外停等。 */
        chassis_set_speed(ref, approach_speed, REF_CLIMB);
        climb_set_leg_length(ctx, ref, CLIMB_PULL_LENGTH_M);
        ctx->motionStartLength = CLIMB_PULL_LENGTH_M;
        climb_enter_state(ctx, CLIMB_STAND_UP, now);
        break;

    case CLIMB_STAND_UP:
    {
        chassis_set_speed(ref, approach_speed, REF_CLIMB);

        const float length_set = climb_smooth_length(ctx->motionStartLength, ctx->normalLegLength, now,
                                                     ctx->stateTick, CLIMB_STAND_TIME_MS);

        climb_set_leg_length(ctx, ref, length_set);

        if (climb_condition_hold(ctx, now - ctx->stateTick >= CLIMB_STAND_TIME_MS && standing_stable, now,
                                 CLIMB_STAND_STABLE_MS))
        {
            climb_enter_state(ctx, CLIMB_FINISHED, now);
        }
        else if (now - ctx->stateTick >= CLIMB_STAND_TIMEOUT_MS)
        {
            climb_enter_return(ctx, posture, ref, now);
        }

        break;
    }

    case CLIMB_FINISHED:

        chassis_set_speed(ref, approach_speed, REF_CLIMB);
        climb_set_leg_length(ctx, ref, ctx->normalLegLength);

        if (climb_condition_hold(ctx, standing_stable, now, CLIMB_FINISHED_STABLE_MS))
        {
            ref->lock_state = 0u;

            climb_enter_return(ctx, posture, ref, now);
        }

        break;

    case CLIMB_ABORT:

        chassis_set_speed(ref, 0.0f, REF_CLIMB);
        climb_set_leg_length(ctx, ref, ctx->abortHoldLength);

        if (climb_condition_hold(
                ctx,
                posture_ready && isfinite(leg_length) && input->mode->chassis_mode == ENABLE_CHASSIS &&
                    input->mode->chassis_balancing_mode == BALANCING_READY &&
                    input->mode->sport_mode == NORMAL_MOVING_MODE && input->command->recovery_flag == 0u,
                now, CLIMB_ABORT_RESET_MS))
        {
            ref->lock_state = 0u;

            climb_enter_return(ctx, posture, ref, now);
        }

        break;

    case CLIMB_RETURN_NORMAL:

        if (!isfinite(normal_left) || normal_left <= 0.0f)
            normal_left = ctx->normalLegLength;
        if (!isfinite(normal_right) || normal_right <= 0.0f)
            normal_right = ctx->normalLegLength;
        chassis_set_speed(ref, approach_speed, REF_CLIMB);
        climb_set_leg_targets(ctx, ref,
                              climb_smooth_length(ctx->returnStartLengthL, normal_left, now, ctx->stateTick,
                                                  CLIMB_RETURN_TIME_MS),
                              climb_smooth_length(ctx->returnStartLengthR, normal_right, now, ctx->stateTick,
                                                  CLIMB_RETURN_TIME_MS));
        if (now - ctx->stateTick >= CLIMB_RETURN_TIME_MS)
            climb_reset(ctx);
        break;

    default:

        climb_enter_abort(ctx, posture, now);
        break;
    }

    if (!chassis_climb_allows_position_hold())
        climb_release_position_lock(ref, posture->foot_distance_K);
}
