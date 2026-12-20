#include "gimbal_remote_motion.h"
#include "gimbal_remote_port.h"
#include "gimbal_config.h"
#include "detect_task.h"
#include "cmsis_os.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint32_t mock_ms, locks, notifications;

static remote_input_t current_input;
static remote_input_t pending_input;
static remote_input_t queued_input;
static uint8_t pending_valid;
static uint8_t queue_next_frame;

void remote_input_read(remote_input_t *sample)
{
    assert(sample != 0);
    assert(locks != 0u);
    *sample = current_input;

    /* 模拟接收中断在遥控已复制、运动状态尚未复制时到达。临界区应把中断延迟到快照之后。 */
    if (queue_next_frame)
    {
        queue_next_frame = 0u;
        pending_input = queued_input;
        pending_valid = 1u;
    }
}

void detect_hook(uint8_t toe)
{
    (void)toe;
}

static remote_input_t make_frame(uint32_t sequence, uint32_t sample_ms, int16_t x)
{
    remote_input_t frame = {0};
    frame.sequence = sequence;
    frame.sample_ms = sample_ms;
    frame.valid = 1u;
    frame.online = 1u;
    frame.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES;
    frame.channel_mask = 0x1Fu;
    frame.switch_mask = 0x1Fu;
    frame.rc.s[GIMBAL_MODE_CHANNEL] = 1u;
    frame.rc.ch[CHASSIS_X_CHANNEL] = x;
    return frame;
}

static void accept_frame(const remote_input_t *frame)
{
    current_input = *frame;
    gimbal_remote_on_frame(frame);
}

int main(void)
{
    gimbal_remote_snapshot_t snapshot;
    const remote_input_t first = make_frame(1u, 100u, 0);
    const remote_input_t second = make_frame(2u, 110u, 100);

    mock_ms = 100u;
    accept_frame(&first);

    gimbal_remote_snapshot(&snapshot);
    assert(snapshot.input.sequence == 1u);
    assert(snapshot.motion.sample_sequence == 1u);
    assert(snapshot.motion.seen && snapshot.motion.valid && snapshot.motion.neutral);
    assert(snapshot.input.rc.ch[CHASSIS_X_CHANNEL] == 0);
    assert(locks == 0u);
    gimbal_remote_snapshot(0);

    /* 第二帧在快照临界区读取遥控之后“到达”，应排队而不是混入本快照。 */
    mock_ms = 110u;
    queued_input = second;
    queue_next_frame = 1u;
    gimbal_remote_snapshot(&snapshot);
    assert(pending_valid == 1u);
    assert(snapshot.input.sequence == 1u);
    assert(snapshot.motion.sample_sequence == 1u);
    assert(snapshot.input.rc.ch[CHASSIS_X_CHANNEL] == 0);
    assert(locks == 0u);

    /* 临界区退出后中断才完成。下一次快照整体切到第二帧。 */
    current_input = pending_input;
    gimbal_remote_on_frame(&pending_input);
    pending_valid = 0u;
    gimbal_remote_snapshot(&snapshot);
    assert(snapshot.input.sequence == 2u);
    assert(snapshot.motion.sample_sequence == 2u);
    assert(snapshot.input.rc.ch[CHASSIS_X_CHANNEL] == 100);
    assert(snapshot.motion.seen && snapshot.motion.valid && !snapshot.motion.neutral);
    assert(gimbal_remote_motion_sample().sample_sequence == 2u);

    puts("PASS remote+motion pair snapshot (simulated interrupt mask, no preemption)");
    return 0;
}
