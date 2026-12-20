#ifndef UART_TASK_H
#define UART_TASK_H

#include "robot_link_frames.h"
#include "gimbal_motion_cycle.h"

/* 板间通信的统一调试视图；底层计数符号保留给调试器。 */
typedef struct
{
    uint32_t uart_rx_errors;
    uint32_t uart_tx_errors;
    uint32_t checksum_errors;
    gimbal_motion_tx_diagnostics_t motion_tx;
    uint8_t motion_tx_blockers;
} gimbal_link_diagnostics_t;

void gimbal_link_diagnostics_snapshot(gimbal_link_diagnostics_t *diagnostics);
void uart_task(void const *pvParameters);
referee_data_t *get_referee_data(void);

#endif
