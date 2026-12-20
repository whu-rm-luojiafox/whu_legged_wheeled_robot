#include "uart_task.h"
#include "bsp_link_uart.h"
#include "gimbal_link_tx.h"
#include "cmsis_os.h"
#include <assert.h>
#include <stdio.h>

uint32_t mock_ms, locks, notifications;
extern volatile uint32_t gimbal_uart_tx_errors;

gimbal_motion_input_t gimbal_remote_motion_sample(void)
{
    return (gimbal_motion_input_t){0};
}

void bsp_link_start(void)
{
}

uint8_t bsp_link_write_dma(const uint8_t *data, uint16_t size)
{
    (void)data;
    (void)size;
    return 0u;
}

void osDelay(unsigned ticks)
{
    (void)ticks;
}

int main(void)
{
    robot_referee_frame_t frame = {0};
    uint8_t *bytes = (uint8_t *)&frame;
    gimbal_link_diagnostics_t diagnostics;
    const gimbal_motion_tx_report_t report = {
        .blockers = GIMBAL_MOTION_INPUT_CHANGED, .input_age_ms = 7u};

    gimbal_link_tx_init();
    board_link_error();
    gimbal_uart_tx_errors = 1u;

    frame.header.sof1 = ROBOT_LINK_SOF1;
    frame.header.sof2 = ROBOT_LINK_SOF2;
    frame.shoot_speed = 12.0f;
    robot_link_referee_frame_seal(&frame);
    frame.shoot_speed = 13.0f;
    for (size_t i = 0; i < sizeof frame; ++i)
        board_link_byte(bytes[i]);

    gimbal_link_tx_record_tx(report, 0u);
    gimbal_link_diagnostics_snapshot(&diagnostics);
    assert(diagnostics.uart_rx_errors == 1u);
    assert(diagnostics.uart_tx_errors == 1u);
    assert(diagnostics.checksum_errors == 1u);
    assert(diagnostics.motion_tx.attempts == 1u);
    assert(diagnostics.motion_tx.last_attempt.blockers == GIMBAL_MOTION_INPUT_CHANGED);
    assert(diagnostics.motion_tx.last_attempt.input_age_ms == 7u);
    assert(diagnostics.motion_tx.last_submit_ok == 0u);
    assert(diagnostics.motion_tx_blockers == GIMBAL_MOTION_INPUT_CHANGED);
    assert(locks == 0u);

    puts("PASS unified gimbal link diagnostics include UART, CRC and motion TX counters");
    return 0;
}
