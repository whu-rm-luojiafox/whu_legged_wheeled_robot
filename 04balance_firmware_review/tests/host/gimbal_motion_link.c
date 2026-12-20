#include "chassis_command.h"
#include "gimbal_motion_cycle.h"
#include "robot_link_rx.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

_Static_assert(sizeof(chassis_data_t) == 48u, "motion status must preserve the legacy payload size");
_Static_assert(sizeof(robot_command_frame_t) == 52u, "motion cycle must preserve the command frame size");
_Static_assert(offsetof(chassis_data_t, operator_motion_inhibited) == 35u, "legacy reserved byte");

static void check_hold(const chassis_command_t *command)
{
    assert(command->vx_set == 0 && command->vy_set == 0 && command->wz_set == 0);
    assert(!command->jump_flag && !command->climb_flag && !command->recovery_flag);
    assert(command->auto_flag == 1u);
}

static void test_motion_policy(void)
{
    gimbal_motion_guard_t guard = {.hold_height_m = .19f};
    chassis_data_t candidate = {.chassis_mode = CHASSIS_MOVE_ON, .high_set = .24f};
    gimbal_motion_input_t input = {0};
    chassis_data_t frame = {.yaw_angle = 82.0f, .pitch_angle = 4.0f, .yaw_gyro = .2f};
    chassis_command_t received = {0};
    chassis_link_status_t status = {0};

    gimbal_motion_snapshot_t snapshot = gimbal_motion_update(&guard, &candidate, input, 0u);
    assert(gimbal_motion_apply(&frame, &snapshot, input, 0u) == GIMBAL_MOTION_NO_INPUT);
    assert(frame.chassis_mode == CHASSIS_MODE_OFF);
    chassis_command_update(&received, &status, &frame, 1u, 0u, 0u);
    assert(status.fresh && !chassis_command_motion_ready(&status));
    assert(received.chassis_mode == CHASSIS_MODE_OFF);
    check_hold(&received);

    input = gimbal_motion_observe(input, 1u, 1u, UINT32_MAX - 10u);
    snapshot = gimbal_motion_update(&guard, &candidate, input, input.received_ms);
    assert(snapshot.blockers == GIMBAL_MOTION_WAIT_NEUTRAL);
    candidate.vx_set = 1.2f;
    candidate.vy_set = -.3f;
    candidate.wz_set = .7f;
    candidate.jump_flag = candidate.climb_flag = candidate.recovery_flag = 1u;
    snapshot = gimbal_motion_update(&guard, &candidate, input, 89u);
    assert(gimbal_motion_apply(&frame, &snapshot, input, 89u) == 0u); /* age exactly 100 ms */
    chassis_command_update(&received, &status, &frame, 2u, 89u, 89u);
    assert(chassis_command_motion_ready(&status));
    assert(received.vx_set == 1.2f && received.vy_set == -.3f && received.wz_set == .7f);
    assert(received.jump_flag && received.climb_flag && received.recovery_flag);

    assert(gimbal_motion_apply(&frame, &snapshot, input, 90u) & GIMBAL_MOTION_INPUT_STALE);
    assert(frame.operator_motion_inhibited && !frame.vx_set && !frame.vy_set && !frame.wz_set);
    /* A timely inhibited frame cannot alter the last accepted mode or height. */
    frame.chassis_mode = CHASSIS_MODE_OFF;
    frame.high_set = .35f;
    for (uint32_t i = 3; i < 40; ++i)
    {
        const uint32_t ms = i * 10u + 90u;
        chassis_command_update(&received, &status, &frame, i, ms, ms);
        assert(status.fresh && !status.timeout_events && !chassis_command_motion_ready(&status));
        assert(received.high_set == .24f && received.chassis_mode == CHASSIS_MOVE_ON);
        check_hold(&received);
    }
    chassis_command_update(&received, &status, &frame, 39u, 480u, 581u);
    assert(!status.fresh && status.timeout_events == 1u);

    /* Fresh radio traffic cannot extend the life of an old composed command. */
    input = gimbal_motion_observe(input, 1u, 1u, 600u);
    assert(input.fault_sequence == 1u);
    assert(gimbal_motion_apply(&frame, &snapshot, input, 600u) ==
           (GIMBAL_MOTION_SNAPSHOT_STALE | GIMBAL_MOTION_INPUT_CHANGED));
    input = gimbal_motion_observe(input, 0u, 0u, 600u);
    assert(input.fault_sequence == 2u);
    snapshot = gimbal_motion_update(&guard, &candidate, input, 600u);
    assert(snapshot.blockers == GIMBAL_MOTION_INPUT_INVALID);
    input = gimbal_motion_observe(input, 1u, 0u, 601u);
    snapshot = gimbal_motion_update(&guard, &candidate, input, 601u);
    assert(snapshot.blockers == GIMBAL_MOTION_WAIT_NEUTRAL);
    input = gimbal_motion_observe(input, 1u, 1u, 602u);
    snapshot = gimbal_motion_update(&guard, &candidate, input, 602u);
    assert(snapshot.blockers == GIMBAL_MOTION_WAIT_NEUTRAL && !guard.ready);
    candidate.vx_set = candidate.vy_set = candidate.wz_set = 0.0f;
    candidate.jump_flag = candidate.climb_flag = candidate.recovery_flag = 0u;
    snapshot = gimbal_motion_update(&guard, &candidate, input, 603u);
    assert(snapshot.blockers == GIMBAL_MOTION_WAIT_NEUTRAL && guard.ready);
    snapshot = gimbal_motion_update(&guard, &candidate, input, 604u);
    assert(gimbal_motion_apply(&frame, &snapshot, input, 604u) == 0u);
    chassis_command_update(&received, &status, &frame, 40u, 604u, 604u);
    assert(chassis_command_motion_ready(&status) && !received.recovery_flag);
    assert(frame.yaw_angle == 82.0f && frame.pitch_angle == 4.0f && frame.yaw_gyro == .2f);

    /* An invalid sample followed by a valid sample still invalidates the pending snapshot. */
    input = gimbal_motion_observe(input, 0u, 0u, 605u);
    input = gimbal_motion_observe(input, 1u, 1u, 605u);
    assert(gimbal_motion_apply(&frame, &snapshot, input, 605u) == GIMBAL_MOTION_INPUT_CHANGED);
    candidate.vx_set = NAN;
    snapshot = gimbal_motion_update(&guard, &candidate, input, 605u);
    assert(snapshot.blockers & GIMBAL_MOTION_COMMAND_INVALID);
    assert(gimbal_motion_apply(&frame, &snapshot, input, 605u) & GIMBAL_MOTION_COMMAND_INVALID);
    assert(frame.vx_set == 0.0f);
    puts("PASS operator loss, fresh board link, neutral recovery, wraparound and stale publication");
}

static void receive_frame(robot_link_rx_t *rx, robot_rx_frame_t *received, const robot_command_frame_t *sent)
{
    robot_command_frame_t sealed = *sent;
    robot_link_command_frame_seal(&sealed);
    const uint8_t *bytes = (const uint8_t *)&sealed;
    for (size_t i = 0; i < sizeof sealed; ++i)
        assert(!!robot_link_rx_push(rx, bytes[i], received) == (i + 1u == sizeof sealed));
}

static void test_motion_cycle(void)
{
    gimbal_motion_cycle_t cycle;
    gimbal_motion_cycle_init(&cycle);
    gimbal_motion_publication_t publication = {0};
    gimbal_motion_tx_diagnostics_t tx = {0};
    gimbal_motion_input_t input = {0};
    chassis_data_t candidate = {.chassis_mode = CHASSIS_MOVE_ON, .high_set = .24f};
    robot_command_frame_t frame = {.header = {ROBOT_LINK_SOF1, ROBOT_LINK_SOF2}};
    frame.command.pitch_angle = 4.0f;
    robot_link_rx_t rx = {0};
    robot_rx_frame_t received_frame = {0};
    chassis_command_t command = {0};
    chassis_link_status_t link = {0};

    gimbal_motion_tx_report_t attempt = gimbal_motion_cycle_prepare_tx(&frame.command, &publication, input, 300u);
    assert(attempt.blockers == (GIMBAL_MOTION_NO_INPUT | GIMBAL_MOTION_NO_PUBLICATION));
    assert(attempt.publication_age_ms == UINT32_MAX && attempt.source_age_ms == UINT32_MAX);
    assert(attempt.input_age_ms == UINT32_MAX && frame.command.chassis_mode == CHASSIS_MODE_OFF);

    input = gimbal_motion_observe(input, 1u, 1u, 301u);
    assert(gimbal_motion_cycle_step(&cycle, &candidate, input, input, 302u, &publication));
    assert(publication.motion.blockers == GIMBAL_MOTION_WAIT_NEUTRAL);
    candidate.vx_set = .6f;
    candidate.high_set = .24f;
    assert(gimbal_motion_cycle_step(&cycle, &candidate, input, input, 303u, &publication));
    attempt = gimbal_motion_cycle_prepare_tx(&frame.command, &publication, input, 304u);
    assert(!attempt.blockers && attempt.publication_age_ms == 1u && attempt.source_age_ms == 3u);
    assert(attempt.input_age_ms == 3u && attempt.publication_sequence == 2u);
    gimbal_motion_cycle_record_tx(&tx, attempt, 1u);
    receive_frame(&rx, &received_frame, &frame);
    chassis_command_update(&command, &link, &received_frame.command, 1u, 304u, 304u);
    assert(chassis_command_motion_ready(&link) && command.vx_set == .6f);

    /* 等时刻收到两份输入时也能发现指令计算跨样本。 */
    const gimbal_motion_input_t before = input;
    input = gimbal_motion_observe(input, 1u, 0u, input.received_ms);
    candidate.high_set = .31f;
    candidate.vx_set = -.6f;
    assert(!gimbal_motion_cycle_step(&cycle, &candidate, before, input, 305u, &publication));
    assert(cycle.discarded_cycles == 1u && publication.sequence == 2u && candidate.high_set == .24f);
    attempt = gimbal_motion_cycle_prepare_tx(&frame.command, &publication, input, 305u);
    assert(!attempt.blockers && frame.command.vx_set == .6f);

    /* 更新遥控观测不会延续一个已经停发的运动发布周期。 */
    const gimbal_motion_input_t newer = gimbal_motion_observe(input, 1u, 0u, 400u);
    attempt = gimbal_motion_cycle_prepare_tx(&frame.command, &publication, newer, 404u);
    assert(attempt.blockers == GIMBAL_MOTION_SNAPSHOT_STALE && attempt.input_age_ms == 4u);

    /* 一次被拒绝的发送不能刷新接收端状态，也不能覆盖上次成功提交记录。 */
    input = gimbal_motion_observe(input, 0u, 0u, 309u);
    input = gimbal_motion_observe(input, 1u, 0u, 309u);
    attempt = gimbal_motion_cycle_prepare_tx(&frame.command, &publication, input, 310u);
    assert(attempt.blockers == GIMBAL_MOTION_INPUT_CHANGED && !frame.command.vx_set);
    gimbal_motion_cycle_record_tx(&tx, attempt, 0u);
    assert(tx.attempts == 2u && tx.queued_count == 1u && !tx.last_submit_ok);
    assert(tx.last_attempt.blockers == GIMBAL_MOTION_INPUT_CHANGED && !tx.last_queued.blockers);
    chassis_command_update(&command, &link, &received_frame.command, 1u, 304u, 310u);
    assert(chassis_command_motion_ready(&link) && command.vx_set == .6f);

    chassis_command_t timed_out_command = command;
    chassis_link_status_t timed_out_link = link;
    chassis_command_update(&timed_out_command, &timed_out_link, &received_frame.command, 1u, 304u, 405u);
    assert(chassis_command_motion_link(&timed_out_link) == CHASSIS_MOTION_LINK_UNAVAILABLE);
    check_hold(&timed_out_command);

    gimbal_motion_cycle_record_tx(&tx, attempt, 1u);
    receive_frame(&rx, &received_frame, &frame);
    chassis_command_update(&command, &link, &received_frame.command, 2u, 311u, 311u);
    assert(chassis_command_motion_link(&link) == CHASSIS_MOTION_LINK_OPERATOR_INHIBITED);
    assert(tx.last_queued.blockers == GIMBAL_MOTION_INPUT_CHANGED && frame.command.pitch_angle == 4.0f);
    check_hold(&command);

    input = gimbal_motion_observe(input, 1u, 1u, 312u);
    candidate.vx_set = 0.0f;
    assert(gimbal_motion_cycle_step(&cycle, &candidate, input, input, 312u, &publication));
    assert(publication.motion.blockers == GIMBAL_MOTION_WAIT_NEUTRAL);
    assert(gimbal_motion_cycle_step(&cycle, &candidate, input, input, 313u, &publication));
    assert(!publication.motion.blockers);

    gimbal_motion_cycle_t independent;
    gimbal_motion_cycle_init(&independent);
    assert(!independent.guard.ready && cycle.guard.ready);
    gimbal_motion_cycle_init(&cycle);
    assert(!cycle.guard.ready && !cycle.discarded_cycles && !cycle.publication_sequence);
    puts("PASS independent gimbal motion cycles, mixed-sample rejection, UART busy and command frame loopback");
}

int main(void)
{
    test_motion_policy();
    test_motion_cycle();
}
