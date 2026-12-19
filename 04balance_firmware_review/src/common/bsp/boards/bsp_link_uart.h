#ifndef BSP_LINK_UART_H
#define BSP_LINK_UART_H
#include "firmware_types.h"

/* USART1 板间链路。每块板实现两个事件，回调在中断内运行。 */
void board_link_byte(uint8_t byte);
void board_link_error(void);
void bsp_link_start(void);
uint8_t bsp_link_write(uint8_t *data, uint16_t size, uint32_t timeout_ms);
/* 单任务发送，内部拷贝保证上一帧 DMA 完成前内容不变。 */
uint8_t bsp_link_write_dma(const uint8_t *data, uint16_t size);
#endif
