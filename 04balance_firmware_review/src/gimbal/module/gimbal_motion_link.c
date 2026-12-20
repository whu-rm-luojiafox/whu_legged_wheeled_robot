#include "gimbal_motion_link.h"
#include "gimbal_config.h"
#include <math.h>

gimbal_motion_input_t gimbal_motion_observe(gimbal_motion_input_t previous, uint8_t valid, uint8_t neutral,
                                           uint32_t now_ms)
{
    /* 记录两次任务采样之间可能发生的断流或无效帧。 */
    if (!valid || (previous.seen && now_ms - previous.received_ms > GIMBAL_MOTION_INPUT_TIMEOUT_MS))
        ++previous.fault_sequence;
    ++previous.sample_sequence;
    previous.received_ms = now_ms;
    previous.seen = 1u;
    previous.valid = valid;
    previous.neutral = neutral;
    return previous;
}

uint8_t gimbal_motion_input_blockers(gimbal_motion_input_t input, uint32_t now_ms)
{
    if (!input.seen)
        return GIMBAL_MOTION_NO_INPUT;
    if (now_ms - input.received_ms > GIMBAL_MOTION_INPUT_TIMEOUT_MS)
        return GIMBAL_MOTION_INPUT_STALE;
    return input.valid ? 0u : GIMBAL_MOTION_INPUT_INVALID;
}

static uint8_t command_valid(const chassis_data_t *command)
{
    return command->chassis_mode <= CHASSIS_MODE_DEBUG && isfinite(command->high_set) &&
           isfinite(command->vx_set) && isfinite(command->vy_set) && isfinite(command->wz_set) &&
           command->jump_flag <= 1u && command->climb_flag <= 1u && command->recovery_flag <= 1u;
}

gimbal_motion_snapshot_t gimbal_motion_update(gimbal_motion_guard_t *guard, const chassis_data_t *command,
                                              gimbal_motion_input_t input, uint32_t now_ms)
{
    uint8_t blockers = gimbal_motion_input_blockers(input, now_ms);
    if (!command_valid(command))
        blockers |= GIMBAL_MOTION_COMMAND_INVALID;
    if (blockers || input.fault_sequence != guard->fault_sequence)
        guard->ready = 0u;
    guard->fault_sequence = input.fault_sequence;

    if (!blockers && !guard->ready)
    {
        blockers = GIMBAL_MOTION_WAIT_NEUTRAL;
        /* 同时检查新收到的控件和由上一拍键盘状态生成的动作。 */
        guard->ready = input.neutral && command->vx_set == 0.0f && command->vy_set == 0.0f &&
                       fabsf(command->wz_set) <= CHASSIS_RC_DEADLINE * CHASSIS_WZ_RC_SEN &&
                       !command->jump_flag && !command->climb_flag && !command->recovery_flag;
    }

    gimbal_motion_snapshot_t motion = {
        .blockers = blockers,
        .input_seen = input.seen,
        .input_ms = input.received_ms,
        .fault_sequence = input.fault_sequence};
    if (!blockers)
    {
        motion.vx_m_s = command->vx_set;
        motion.vy_m_s = command->vy_set;
        motion.wz_rad_s = command->wz_set;
        motion.jump = command->jump_flag;
        motion.climb = command->climb_flag;
        motion.recovery = command->recovery_flag;
        guard->hold_height_m = command->high_set;
        guard->hold_mode = command->chassis_mode;
    }
    motion.height_m = guard->hold_height_m;
    motion.mode = guard->hold_mode;
    return motion;
}

uint8_t gimbal_motion_apply(chassis_data_t *frame, const gimbal_motion_snapshot_t *motion,
                            gimbal_motion_input_t input, uint32_t now_ms)
{
    uint8_t blockers = motion->blockers | gimbal_motion_input_blockers(input, now_ms);
    if (motion->input_seen && now_ms - motion->input_ms > GIMBAL_MOTION_INPUT_TIMEOUT_MS)
        blockers |= GIMBAL_MOTION_SNAPSHOT_STALE;
    if (motion->input_seen && input.fault_sequence != motion->fault_sequence)
        blockers |= GIMBAL_MOTION_INPUT_CHANGED;

    frame->vx_set = blockers ? 0.0f : motion->vx_m_s;
    frame->vy_set = blockers ? 0.0f : motion->vy_m_s;
    frame->wz_set = blockers ? 0.0f : motion->wz_rad_s;
    frame->jump_flag = blockers ? 0u : motion->jump;
    frame->climb_flag = blockers ? 0u : motion->climb;
    frame->recovery_flag = blockers ? 0u : motion->recovery;
    frame->high_set = motion->height_m;
    frame->chassis_mode = motion->mode;
    frame->operator_motion_inhibited = blockers != 0u;
    return blockers;
}
