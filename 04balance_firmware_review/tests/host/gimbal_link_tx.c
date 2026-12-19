#include "gimbal_link_tx.h"
#include "cmsis_os.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint32_t mock_ms, locks, notifications;

static void fill_frame(chassis_data_t *frame, uint8_t pattern)
{
    memset(frame, pattern, sizeof *frame);
    frame->vx_set = 1.25f;
    frame->chassis_mode = CHASSIS_MOVE_ON;
    frame->operator_motion_inhibited = 0;
}

int main(void)
{
    chassis_data_t first, second, out;
    out = (chassis_data_t){.vx_set = -1.0f};
    fill_frame(&first, 0x11u);
    fill_frame(&second, 0x22u);

    gimbal_link_tx_init();
    assert(locks == 0u);
    assert(gimbal_link_tx_snapshot(&out) == 0u);
    assert(memcmp(&out, &(chassis_data_t){0}, sizeof out) == 0);
    assert(gimbal_link_tx_snapshot(0) == 0u);

    gimbal_link_tx_publish(&first);
    assert(gimbal_link_tx_snapshot(&out) == 1u);
    assert(memcmp(&out, &first, sizeof out) == 0);

    gimbal_link_tx_publish(&second);
    assert(gimbal_link_tx_snapshot(&out) == 2u);
    assert(memcmp(&out, &second, sizeof out) == 0);
    assert(out.vx_set == 1.25f && out.chassis_mode == CHASSIS_MOVE_ON);
    assert(locks == 0u);

    puts("PASS atomically published complete chassis command snapshots");
    return 0;
}
