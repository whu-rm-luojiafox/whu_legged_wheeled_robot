#include "gimbal_link_tx.h"
#include "cmsis_os.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint32_t mock_ms, locks, notifications;

static gimbal_motion_input_t input_at(uint32_t received_ms, uint32_t fault_sequence)
{
    return (gimbal_motion_input_t){
        .seen = 1u, .valid = 1u, .neutral = 1u, .received_ms = received_ms,
        .fault_sequence = fault_sequence, .sample_sequence = 1u};
}

static gimbal_tx_frame_t make_frame(uint32_t sequence, uint32_t cycle_ms, uint8_t inhibited)
{
    gimbal_tx_frame_t frame = {0};
    frame.command.vx_set = 1.25f;
    frame.command.high_set = 0.2f;
    frame.command.chassis_mode = CHASSIS_MOVE_ON;
    frame.command.operator_motion_inhibited = inhibited;
    frame.motion.motion.vx_m_s = 0.4f;
    frame.motion.motion.height_m = 0.2f;
    frame.motion.motion.input_seen = 1u;
    frame.motion.motion.input_ms = cycle_ms;
    frame.motion.motion.fault_sequence = 1u;
    frame.motion.sequence = 3u;
    frame.motion.published_ms = cycle_ms;
    frame.motion.seen = 1u;
    frame.cycle_ms = cycle_ms;
    frame.sequence = sequence;
    frame.valid = 1u;
    return frame;
}

int main(void)
{
    const gimbal_tx_frame_t first = make_frame(1u, 100u, 0u);
    const gimbal_tx_frame_t second = make_frame(2u, 200u, 0u);
    const gimbal_tx_frame_t inhibited = make_frame(3u, 300u, 1u);
    gimbal_tx_frame_t out = {0};
    gimbal_motion_tx_report_t report;

    gimbal_link_tx_init();
    assert(locks == 0u);
    assert(gimbal_link_tx_snapshot(&out) == 0u);
    assert(memcmp(&out, &(gimbal_tx_frame_t){0}, sizeof out) == 0);
    assert(gimbal_link_tx_snapshot(0) == 0u);

    /* 顺序发布/读取和模拟锁状态；本测试没有注入真实任务抢占。 */
    gimbal_link_tx_publish(&first);
    assert(gimbal_link_tx_snapshot(&out) == 1u);
    assert(out.sequence == 1u && memcmp(&out, &first, sizeof out) == 0);
    gimbal_link_tx_publish(&second);
    assert(gimbal_link_tx_snapshot(&out) == 1u);
    assert(out.sequence == 2u && memcmp(&out, &second, sizeof out) == 0);
    assert(locks == 0u);

    /* 序号回绕到零仍是有效发布帧；有效性不再由序号哨兵表达。 */
    const gimbal_tx_frame_t wrapped = make_frame(0u, 100u, 0u);
    gimbal_link_tx_publish(&wrapped);
    assert(gimbal_link_tx_snapshot(&out) == 1u);
    assert(out.valid && out.sequence == 0u);
    assert(gimbal_link_tx_check(&wrapped, input_at(100u, 1u), 120u, &report));

    gimbal_tx_frame_t invalid = {0};
    gimbal_link_tx_publish(&invalid);
    assert(gimbal_link_tx_snapshot(&out) == 1u);
    assert(out.valid && out.sequence == 0u);

    gimbal_motion_input_t latest = input_at(100u, 1u);
    assert(gimbal_link_tx_check(&first, latest, 120u, &report));
    assert(report.blockers == 0u && report.input_age_ms == 20u &&
           report.source_age_ms == 20u);

    latest = input_at(110u, 2u);
    assert(!gimbal_link_tx_check(&first, latest, 120u, &report));
    assert(report.blockers & GIMBAL_MOTION_INPUT_CHANGED);
    assert(report.source_age_ms == 20u);

    assert(!gimbal_link_tx_check(&first, input_at(100u, 1u), 201u, &report));
    assert(report.blockers & GIMBAL_MOTION_SNAPSHOT_STALE);
    assert(report.source_age_ms == 101u);

    /* 已抑制的帧不再改写或重新组合；只要帧本身新鲜就允许发出去。 */
    assert(gimbal_link_tx_check(&inhibited, input_at(110u, 2u), 310u, &report));
    assert(report.blockers == 0u && report.source_age_ms == 10u);

    gimbal_tx_frame_t empty = {0};
    assert(!gimbal_link_tx_check(&empty, latest, 10u, &report));
    assert(report.blockers & GIMBAL_MOTION_NO_PUBLICATION);
    assert(report.source_age_ms == UINT32_MAX);

    puts("PASS sequential snapshot copies and send gate (simulated critical sections, no preemption)");
    return 0;
}
