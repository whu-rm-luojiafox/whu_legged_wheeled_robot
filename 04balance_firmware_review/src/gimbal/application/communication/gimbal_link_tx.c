#include "gimbal_link_tx.h"
#include "gimbal_config.h"
#include "gimbal_motion_link.h"
#include "cmsis_os.h"

/* 单写者发布、任意任务读取。一个快照同时携带控制命令和运动决策。 */
static gimbal_tx_frame_t published_frame;
gimbal_motion_tx_diagnostics_t gimbal_motion_tx_diagnostics;
volatile uint8_t gimbal_motion_tx_blockers = GIMBAL_MOTION_NO_PUBLICATION;

void gimbal_link_tx_init(void)
{
    taskENTER_CRITICAL();
    published_frame = (gimbal_tx_frame_t){0};
    gimbal_motion_tx_diagnostics = (gimbal_motion_tx_diagnostics_t){0};
    gimbal_motion_tx_blockers = GIMBAL_MOTION_NO_PUBLICATION;
    taskEXIT_CRITICAL();
}

void gimbal_link_tx_publish(const gimbal_tx_frame_t *frame)
{
    if (frame == 0 || !frame->valid)
        return;

    taskENTER_CRITICAL();
    published_frame = *frame;
    taskEXIT_CRITICAL();
}

uint8_t gimbal_link_tx_snapshot(gimbal_tx_frame_t *out)
{
    if (out == 0)
        return 0u;

    taskENTER_CRITICAL();
    *out = published_frame;
    const uint8_t valid = out->valid;
    taskEXIT_CRITICAL();
    return valid;
}

uint8_t gimbal_link_tx_check(const gimbal_tx_frame_t *frame, gimbal_motion_input_t latest,
                             uint32_t now_ms, gimbal_motion_tx_report_t *report)
{
    if (frame == 0 || report == 0)
        return 0u;

    /* 三组年龄都换算到本次发送检查时刻，不混入帧生成时的旧年龄。 */
    *report = frame->report;
    report->input_age_ms = latest.seen ? now_ms - latest.received_ms : UINT32_MAX;
    report->publication_sequence = frame->motion.sequence;
    report->publication_age_ms =
        frame->motion.seen ? now_ms - frame->motion.published_ms : UINT32_MAX;
    report->source_age_ms = frame->motion.motion.input_seen
                                ? now_ms - frame->motion.motion.input_ms
                                : UINT32_MAX;

    uint8_t blockers = 0u;
    if (!frame->valid)
    {
        blockers |= GIMBAL_MOTION_NO_PUBLICATION;
    }
    else if (now_ms - frame->cycle_ms > GIMBAL_MOTION_PUBLICATION_TIMEOUT_MS)
    {
        blockers |= GIMBAL_MOTION_SNAPSHOT_STALE;
    }
    else if (!frame->command.operator_motion_inhibited)
    {
        /* 已抑制的帧可以继续发送；有效运动帧必须与当前遥控故障序号一致。 */
        if (!frame->motion.seen)
            blockers |= GIMBAL_MOTION_NO_PUBLICATION;
        else if (frame->motion.motion.input_seen &&
                 (now_ms - frame->motion.motion.input_ms > GIMBAL_MOTION_INPUT_TIMEOUT_MS ||
                  now_ms - frame->motion.published_ms > GIMBAL_MOTION_PUBLICATION_TIMEOUT_MS))
            blockers |= GIMBAL_MOTION_SNAPSHOT_STALE;

        blockers |= gimbal_motion_input_blockers(latest, now_ms);
        if (frame->motion.seen && frame->motion.motion.input_seen &&
            latest.fault_sequence != frame->motion.motion.fault_sequence)
            blockers |= GIMBAL_MOTION_INPUT_CHANGED;
    }

    report->blockers |= blockers;
    return blockers == 0u;
}

void gimbal_link_tx_record_tx(gimbal_motion_tx_report_t report, uint8_t accepted)
{
    taskENTER_CRITICAL();
    gimbal_motion_tx_blockers = report.blockers;
    gimbal_motion_cycle_record_tx(&gimbal_motion_tx_diagnostics, report, accepted);
    taskEXIT_CRITICAL();
}

void gimbal_link_tx_diagnostics_snapshot(gimbal_motion_tx_diagnostics_t *diagnostics,
                                         uint8_t *blockers)
{
    taskENTER_CRITICAL();
    if (diagnostics != 0)
        *diagnostics = gimbal_motion_tx_diagnostics;
    if (blockers != 0)
        *blockers = gimbal_motion_tx_blockers;
    taskEXIT_CRITICAL();
}
