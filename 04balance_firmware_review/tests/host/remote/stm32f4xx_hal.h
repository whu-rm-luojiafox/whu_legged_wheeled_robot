#pragma once
#include <stdint.h>

typedef struct
{
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t CR3;
} USART_TypeDef;

typedef struct
{
    volatile uint32_t CR;
    volatile uint32_t NDTR;
    volatile uint32_t M0AR;
    volatile uint32_t M1AR;
    volatile uint32_t PAR;
} DMA_Stream_TypeDef;

typedef struct
{
    USART_TypeDef *Instance;
    struct
    {
        uint32_t BaudRate;
        uint32_t WordLength;
        uint32_t StopBits;
        uint32_t Parity;
    } Init;
} UART_HandleTypeDef;

typedef struct
{
    DMA_Stream_TypeDef *Instance;
} DMA_HandleTypeDef;

extern USART_TypeDef usart6_reg;
extern DMA_Stream_TypeDef dma1_stream1;
extern DMA_Stream_TypeDef fake_usart6_dma;

#define USART6 (&usart6_reg)
#define DMA1_Stream1 (&dma1_stream1)

#define UART_FLAG_RXNE 0x00000020u
#define UART_FLAG_IDLE 0x00000010u
#define DMA_SxCR_EN 0x00000001u
#define DMA_SxCR_CT 0x00080000u
#define DMA_SxCR_DBM 0x00000400u

#define __HAL_UART_CLEAR_PEFLAG(handle) ((void)(handle))
#define __HAL_DMA_DISABLE(handle) ((handle)->Instance->CR &= ~DMA_SxCR_EN)
#define __HAL_DMA_ENABLE(handle) ((handle)->Instance->CR |= DMA_SxCR_EN)

#define UART_WORDLENGTH_8B 0u
#define UART_STOPBITS_2 2u
#define UART_PARITY_EVEN 1u
#define HAL_OK 0

int HAL_UART_Init(UART_HandleTypeDef *uart);
