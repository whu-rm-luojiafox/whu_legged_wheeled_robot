#include "remote_control.h"
#include "remote_input_codec.h"
#include "bsp_dma_handles.h"
#include "bsp_rc.h"
#include "cmsis_os.h"
#include "main.h"
#include "usart.h"
#include "crc8_crc16.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USART_TypeDef usart6_reg;
DMA_Stream_TypeDef dma1_stream1;
DMA_Stream_TypeDef fake_usart6_dma;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart6_rx;
uint32_t locks;
static uint32_t now_ms;

void USART6_IRQHandler(void);

uint32_t HAL_GetTick(void)
{
    return now_ms;
}

int HAL_UART_Init(UART_HandleTypeDef *uart)
{
    (void)uart;
    return HAL_OK;
}

static uint8_t *rx_buffers[2];
static uint16_t rx_buffer_size;
static unsigned callback_count;
static remote_input_t last_callback;

void RC_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    rx_buffers[0] = rx1_buf;
    rx_buffers[1] = rx2_buf;
    rx_buffer_size = dma_buf_num;
    hdma_usart6_rx.Instance = &fake_usart6_dma;
    fake_usart6_dma.NDTR = dma_buf_num;
    fake_usart6_dma.CR = DMA_SxCR_EN;
}

void RC_restart(uint16_t dma_buf_num)
{
    fake_usart6_dma.NDTR = dma_buf_num;
}

void RC_unable(void)
{
}

void gimbal_remote_on_frame(const remote_input_t *sample)
{
    ++callback_count;
    last_callback = *sample;
}

static void put_bits(uint8_t *bytes, unsigned offset, unsigned value, unsigned count)
{
    for (unsigned bit = 0; bit < count; ++bit)
    {
        const uint8_t mask = (uint8_t)(1u << ((offset + bit) % 8u));
        if ((value >> bit) & 1u)
            bytes[(offset + bit) / 8u] |= mask;
        else
            bytes[(offset + bit) / 8u] &= (uint8_t)~mask;
    }
}

static void build_frame(uint8_t *frame, uint16_t channel0_raw)
{
    memset(frame, 0, REMOTE_INPUT_RX_FRAME_LENGTH);
#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_ET08A
    frame[0] = 0x0Fu;
    frame[24] = 0x00u;
    put_bits(frame + 1, 0u, channel0_raw, 11u);
#else
    frame[0] = 0xA9u;
    frame[1] = 0x53u;
    put_bits(frame + 2, 0u, channel0_raw, 11u);
    append_CRC16_check_sum(frame, REMOTE_INPUT_VT03_FRAME_LENGTH);
#endif
}

static uint16_t normalized_to_raw(int16_t normalized)
{
#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_ET08A
    return (uint16_t)(GIMBAL_ET08A_CHANNEL_CENTER + normalized);
#else
    return (uint16_t)(RC_CH_VALUE_OFFSET + normalized);
#endif
}

static void prepare_dma(uint8_t completed_buffer, uint16_t received)
{
    fake_usart6_dma.CR = DMA_SxCR_EN |
                         (completed_buffer ? DMA_SxCR_CT : 0u);
    fake_usart6_dma.NDTR = rx_buffer_size - received;
    usart6_reg.SR = UART_FLAG_IDLE;
}

int main(void)
{
    uint8_t frame[REMOTE_INPUT_RX_FRAME_LENGTH];
    remote_input_t sample;
    const int16_t expected0 = 100;
    const int16_t expected1 = -100;

    huart6.Instance = &usart6_reg;
    dma1_stream1.CR = 0x12345678u;
    remote_control_init();
    assert(rx_buffer_size == 2u * REMOTE_INPUT_RX_FRAME_LENGTH);
    assert(hdma_usart6_rx.Instance == &fake_usart6_dma);

    /* 当前 DMA 指向缓冲 0：中断切换 CT 后处理缓冲 0，不能触碰 DMA1 Stream1。 */
    build_frame(frame, normalized_to_raw(expected0));
    memcpy(rx_buffers[0], frame, sizeof frame);
    prepare_dma(0u, sizeof frame);
    now_ms = 100u;
    USART6_IRQHandler();
    assert(callback_count == 1u);
    assert(last_callback.rc.ch[0] == expected0);
    assert(last_callback.valid && last_callback.online && last_callback.sequence == 1u);
    assert(fake_usart6_dma.CR & DMA_SxCR_CT);
    assert(fake_usart6_dma.NDTR == rx_buffer_size);
    assert(dma1_stream1.CR == 0x12345678u);
    remote_input_read(&sample);
    assert(sample.sequence == 1u && sample.rc.ch[0] == expected0);
#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_ET08A
    assert(!(sample.capabilities & REMOTE_INPUT_CAP_KEYBOARD));
    assert(!(sample.capabilities & REMOTE_INPUT_CAP_MOUSE));
#else
    assert(sample.capabilities & REMOTE_INPUT_CAP_KEYBOARD);
#endif
    assert(locks == 0u);

    /* DMA 指向缓冲 1：反向切换并处理缓冲 1。 */
    build_frame(frame, normalized_to_raw(expected1));
    memcpy(rx_buffers[1], frame, sizeof frame);
    prepare_dma(1u, sizeof frame);
    now_ms = 110u;
    USART6_IRQHandler();
    assert(callback_count == 2u);
    assert(last_callback.rc.ch[0] == expected1 && last_callback.sequence == 2u);
    assert(!(fake_usart6_dma.CR & DMA_SxCR_CT));
    assert(dma1_stream1.CR == 0x12345678u);
    remote_input_read(&sample);
    assert(sample.sequence == 2u && sample.sample_ms == 110u);

    /* 长度不完整时不发布新帧，也不改变 DMA 切换方向。 */
    fake_usart6_dma.CR = DMA_SxCR_EN;
    fake_usart6_dma.NDTR = rx_buffer_size - (REMOTE_INPUT_RX_FRAME_LENGTH - 1u);
    usart6_reg.SR = UART_FLAG_IDLE;
    USART6_IRQHandler();
    assert(callback_count == 2u);
    assert(fake_usart6_dma.CR & DMA_SxCR_CT);
    remote_input_read(&sample);
    assert(sample.sequence == 2u && sample.rc.ch[0] == expected1);
    assert(locks == 0u);

    puts("PASS gimbal remote ISR toggles the USART6 DMA handle and never DMA1 Stream1");
    return 0;
}
