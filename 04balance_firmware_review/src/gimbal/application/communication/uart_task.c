#include "uart_task.h"
#include "robot_link_rx.h"
#include "string.h"
#include "gimbal_link_tx.h"
#include "gimbal_motion_runtime.h"
#include "bsp_link_uart.h"
#include "cmsis_os.h"

uart_data_t uart_data;
static robot_link_rx_t link_rx;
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

void uart_task(void const *pvParameters)
{
    uart_data.header.sof1 = ROBOT_LINK_SOF1;
    uart_data.header.sof2 = ROBOT_LINK_SOF2;
    bsp_link_start();
    while (1)
    {
        chassis_data_t frame;
        gimbal_link_tx_snapshot(&frame);
        const gimbal_motion_tx_report_t attempt = gimbal_motion_runtime_prepare_tx(&frame);
        memcpy(&uart_data.command, &frame, sizeof frame);
        const uint8_t accepted = bsp_link_write_dma((const uint8_t *)&uart_data, sizeof uart_data);
        gimbal_motion_runtime_record_tx(attempt, accepted);
        if (!accepted)
            ++gimbal_uart_tx_errors;
        osDelay(10);
    }
}

referee_data_t *get_referee_data(void)
{
    return &referee_data;
}
