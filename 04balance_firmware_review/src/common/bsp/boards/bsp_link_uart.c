#include "bsp_link_uart.h"
#include "usart.h"
#include "robot_board.h"
#include <string.h>

static uint8_t rx_byte;
#if defined(ROBOT_BOARD_CHASSIS)
volatile uint32_t chassis_uart_arm_errors;
#define ARM_ERRORS chassis_uart_arm_errors
#else
volatile uint32_t gimbal_uart_arm_errors;
#define ARM_ERRORS gimbal_uart_arm_errors
#endif

void bsp_link_start(void)
{
    if (HAL_UART_Receive_IT(&huart1, &rx_byte, 1) != HAL_OK)
        ++ARM_ERRORS;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1)
        return;
    board_link_byte(rx_byte);
    bsp_link_start();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart1)
        return;
    board_link_error();
    if (uart->RxState == HAL_UART_STATE_READY)
        bsp_link_start();
}

uint8_t bsp_link_write(uint8_t *data, uint16_t size, uint32_t timeout_ms)
{
    return HAL_UART_Transmit(&huart1, data, size, timeout_ms) == HAL_OK;
}

uint8_t bsp_link_write_dma(const uint8_t *data, uint16_t size)
{
    static uint8_t buffer[64];
    if (!data || !size || size > sizeof buffer || huart1.gState != HAL_UART_STATE_READY)
        return 0;
    memcpy(buffer, data, size);
    return HAL_UART_Transmit_DMA(&huart1, buffer, size) == HAL_OK;
}
