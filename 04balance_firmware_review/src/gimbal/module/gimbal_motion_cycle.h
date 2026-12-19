#ifndef GIMBAL_MOTION_CYCLE_H
#define GIMBAL_MOTION_CYCLE_H

#include "gimbal_motion_link.h"

typedef struct
{
    gimbal_motion_guard_t guard;
    uint32_t publication_sequence, discarded_cycles;
} gimbal_motion_cycle_t;

typedef struct
{
    gimbal_motion_snapshot_t motion;
    uint32_t sequence, published_ms;
    uint8_t seen;
} gimbal_motion_publication_t;

typedef struct
{
    /* UINT32_MAX 表示没有相应的样本或快照。 */
    uint32_t publication_sequence, publication_age_ms, source_age_ms, input_age_ms;
    uint8_t blockers;
} gimbal_motion_tx_report_t;

typedef struct
{
    gimbal_motion_tx_report_t last_attempt, last_queued;
    uint32_t attempts, queued_count;
    uint8_t last_submit_ok;
} gimbal_motion_tx_diagnostics_t;

void gimbal_motion_cycle_init(gimbal_motion_cycle_t *cycle);
/* 指令计算跨过两份遥控样本时，不更新发布。只允许回写工作指令的腿高。 */
uint8_t gimbal_motion_cycle_step(gimbal_motion_cycle_t *cycle, chassis_data_t *command,
                                 gimbal_motion_input_t before, gimbal_motion_input_t after,
                                 uint32_t now_ms, gimbal_motion_publication_t *publication);
gimbal_motion_tx_report_t gimbal_motion_cycle_prepare_tx(chassis_data_t *frame,
                                                       const gimbal_motion_publication_t *publication,
                                                       gimbal_motion_input_t latest, uint32_t now_ms);
void gimbal_motion_cycle_record_tx(gimbal_motion_tx_diagnostics_t *diagnostics,
                                   gimbal_motion_tx_report_t attempt, uint8_t accepted);

#endif
