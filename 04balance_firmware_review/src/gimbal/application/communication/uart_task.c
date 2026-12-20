#include "uart_task.h"
#include "robot_link_rx.h"
#include "string.h"
#include "gimbal_link_tx.h"
#include "gimbal_remote_motion.h"
#include "bsp_link_uart.h"
#include "cmsis_os.h"
#include "main.h"

uart_data_t uart_data;
static robot_link_rx_t link_rx;
/* 发送任务独占的读取缓冲，避免在 256 字任务栈上放置完整发送帧。 */
static gimbal_tx_frame_t tx_frame;
static gimbal_motion_tx_report_t tx_report;
volatile uint32_t gimbal_uart_rx_errors, gimbal_uart_tx_errors;
referee_data_t referee_data;

void board_link_error(void)
{
    ++gimbal_uart_rx_errors;
    link_rx.used = 0;
}

void board_link_byte(uint8_t rx_byte)
{
    robot_link_rx_push(&link_rx, rx_byte, &referee_data);
}

void gimbal_link_diagnostics_snapshot(gimbal_link_diagnostics_t *diagnostics)
{
    if (diagnostics == 0)
        return;

    taskENTER_CRITICAL();
    diagnostics->uart_rx_errors = gimbal_uart_rx_errors;
    diagnostics->uart_tx_errors = gimbal_uart_tx_errors;
    diagnostics->checksum_errors = link_rx.checksum_errors;
    gimbal_link_tx_diagnostics_snapshot(&diagnostics->motion_tx,
                                        &diagnostics->motion_tx_blockers);
    taskEXIT_CRITICAL();
}

void uart_task(void const *pvParameters)
{
    uart_data.header.sof1 = ROBOT_LINK_SOF1;
    uart_data.header.sof2 = ROBOT_LINK_SOF2;
    bsp_link_start();
    while (1)
    {
        gimbal_link_tx_snapshot(&tx_frame);
        /* 先取样本再取时间，避免参数求值顺序造成样本时间晚于检查时间。 */
        const gimbal_motion_input_t latest = gimbal_remote_motion_sample();
        const uint32_t now_ms = HAL_GetTick();
        const uint8_t allowed = gimbal_link_tx_check(&tx_frame, latest, now_ms, &tx_report);
        if (!allowed)
        {
            gimbal_link_tx_record_tx(tx_report, 0u);
            osDelay(10);
            continue;
        }

        memcpy(&uart_data.command, &tx_frame.command, sizeof tx_frame.command);
        robot_link_command_frame_seal(&uart_data);
        const uint8_t accepted = bsp_link_write_dma((const uint8_t *)&uart_data, sizeof uart_data);
        gimbal_link_tx_record_tx(tx_report, accepted);
        if (!accepted)
            ++gimbal_uart_tx_errors;
        osDelay(10);
    }
}

referee_data_t *get_referee_data(void)
{
    return &referee_data;
}
