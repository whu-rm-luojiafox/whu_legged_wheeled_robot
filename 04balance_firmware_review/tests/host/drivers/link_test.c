#include "bsp_link_uart.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart1 = {HAL_UART_STATE_READY, HAL_UART_STATE_READY};
static uint8_t *rx, *tx, received;
static unsigned armed, errors;
void board_link_byte(uint8_t byte) { received = byte; }
void board_link_error(void) { ++errors; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *byte, uint16_t len)
{
    assert(uart == &huart1 && len == 1);
    rx = byte;
    ++armed;
    return HAL_OK;
}
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout)
{
    assert(uart == &huart1 && len == 8 && timeout == 100);
    return HAL_OK;
}
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    assert(len == 52 && uart == &huart1);
    tx = data;
    uart->gState = 0;
    return HAL_OK;
}
int main(void)
{
    UART_HandleTypeDef other = {0};
    bsp_link_start();
    *rx = 0xaa;
    HAL_UART_RxCpltCallback(&other);
    assert(!received && armed == 1);
    HAL_UART_RxCpltCallback(&huart1);
    assert(received == 0xaa && armed == 2);
    HAL_UART_ErrorCallback(&huart1);
    assert(armed == 3 && errors == 1);
    huart1.RxState = 0;
    HAL_UART_ErrorCallback(&huart1);
    assert(armed == 3 && errors == 2);
    uint8_t data[52] = {42};
    assert(bsp_link_write(data, 8, 100));
    assert(bsp_link_write_dma(data, sizeof data));
    memset(data, 0, sizeof data);
    assert(!bsp_link_write_dma(data, sizeof data) && tx[0] == 42);
    puts("PASS: UART receive rearm, error recovery, stable DMA buffer while busy");
    return 0;
}
