#include "gimbal_motion_cycle.h"
#include "gimbal_config.h"
#include <stdint.h>

void gimbal_motion_cycle_init(gimbal_motion_cycle_t *cycle)
{
    *cycle = (gimbal_motion_cycle_t){.guard = {.hold_height_m = GIMBAL_MOTION_INITIAL_HEIGHT_M}};
}

uint8_t gimbal_motion_cycle_step(gimbal_motion_cycle_t *cycle, chassis_data_t *command,
                                 gimbal_motion_input_t before, gimbal_motion_input_t after,
                                 uint32_t now_ms, gimbal_motion_publication_t *publication)
{
    if (before.sample_sequence != after.sample_sequence || before.seen != after.seen)
    {
        /* 保留上一份完整运动快照，发送端仍会复查时效和故障序号。 */
        ++cycle->discarded_cycles;
        command->high_set = cycle->guard.hold_height_m;
        return 0u;
    }

    const gimbal_motion_snapshot_t motion = gimbal_motion_update(&cycle->guard, command, after, now_ms);
    if (motion.blockers)
        command->high_set = motion.height_m;
    *publication = (gimbal_motion_publication_t){
        .motion = motion, .sequence = ++cycle->publication_sequence, .published_ms = now_ms, .seen = 1u};
    return 1u;
}

gimbal_motion_tx_report_t gimbal_motion_cycle_prepare_tx(chassis_data_t *frame,
                                                       const gimbal_motion_publication_t *publication,
                                                       gimbal_motion_input_t latest, uint32_t now_ms)
{
    gimbal_motion_snapshot_t motion = publication->motion;
    const uint32_t publication_age = now_ms - publication->published_ms;
    if (!publication->seen)
    {
        motion = (gimbal_motion_snapshot_t){
            .height_m = GIMBAL_MOTION_INITIAL_HEIGHT_M, .blockers = GIMBAL_MOTION_NO_PUBLICATION};
    }
    else if (publication_age > GIMBAL_MOTION_PUBLICATION_TIMEOUT_MS)
        motion.blockers |= GIMBAL_MOTION_SNAPSHOT_STALE;

    return (gimbal_motion_tx_report_t){
        .publication_sequence = publication->sequence,
        .publication_age_ms = publication->seen ? publication_age : UINT32_MAX,
        .source_age_ms = motion.input_seen ? now_ms - motion.input_ms : UINT32_MAX,
        .input_age_ms = latest.seen ? now_ms - latest.received_ms : UINT32_MAX,
        .blockers = gimbal_motion_apply(frame, &motion, latest, now_ms)};
}

void gimbal_motion_cycle_record_tx(gimbal_motion_tx_diagnostics_t *diagnostics,
                                   gimbal_motion_tx_report_t attempt, uint8_t accepted)
{
    diagnostics->last_attempt = attempt;
    ++diagnostics->attempts;
    diagnostics->last_submit_ok = accepted;
    if (accepted)
    {
        diagnostics->last_queued = attempt;
        ++diagnostics->queued_count;
    }
}
