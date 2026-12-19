#ifndef BSP_SPI_H
#define BSP_SPI_H
#include "firmware_types.h"

void bsp_spi1_dma_start(uint8_t *tx, uint8_t *rx, uint16_t length);

void bsp_spi1_prepare_imu(uint8_t *tx, uint8_t *rx, uint16_t length);
uint8_t bsp_spi1_dma_busy(void);
uint8_t bsp_spi1_take_completion(void);
#endif
