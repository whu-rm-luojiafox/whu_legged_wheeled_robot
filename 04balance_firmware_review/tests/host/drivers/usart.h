#pragma once
#include <stdint.h>
typedef struct { unsigned RxState, gState; } UART_HandleTypeDef;
extern UART_HandleTypeDef huart1;
enum { HAL_OK, HAL_UART_STATE_READY };
int HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
int HAL_UART_Transmit(UART_HandleTypeDef *, uint8_t *, uint16_t, uint32_t);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
