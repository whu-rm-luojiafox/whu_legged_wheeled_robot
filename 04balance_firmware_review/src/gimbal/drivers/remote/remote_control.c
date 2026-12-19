/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file    remote_control.c
  * @brief   USART6 遥控接收、DMA 双缓冲维护和输入快照发布。
  * @note    协议解码在 remote_input_codec.c；本文件只处理板级接收时序。
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
  *
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "remote_control.h"
#include "remote_input_codec.h"
#include "bsp_dma_handles.h"
#include "bsp_rc.h"
#include "bsp_usart.h"
#include "cmsis_os.h"
#include "gimbal_remote_port.h"
#include "main.h"
#include "usart.h"

#define RC_CHANNEL_ERROR_LIMIT 700
#define REMOTE_RX_BUFFER_SIZE (2u * REMOTE_INPUT_RX_FRAME_LENGTH)

/* 保留现有调试符号。任务通过 remote_input_read 读取完整快照。 */
remote_input_t rc_ctrl;
static uint8_t remote_rx_buffer[2][REMOTE_RX_BUFFER_SIZE];
static uint32_t remote_rx_sequence;

static int16_t remote_control_abs(int16_t value)
{
    return value > 0 ? value : (int16_t)-value;
}

static void remote_control_reset_invalid_data(void)
{
    remote_input_t safe = rc_ctrl;
    for (uint8_t i = 0; i < REMOTE_INPUT_CHANNEL_COUNT; ++i)
        safe.rc.ch[i] = 0;
    for (uint8_t i = 0; i < REMOTE_INPUT_SWITCH_COUNT; ++i)
        safe.rc.s[i] = 0;
    safe.mouse.x = 0;
    safe.mouse.y = 0;
    safe.mouse.z = 0;
    safe.mouse.press_l = 0;
    safe.mouse.press_r = 0;
    safe.mouse.press_m = 0;
    safe.key.v = 0;
    safe.valid = 0;
    rc_ctrl = safe;
}

void remote_control_init(void)
{
#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_ET08A
    /* W.BUS 为 100000 8E2；电平反相需要接收机/外部电路配合。 */
    huart6.Init.BaudRate = GIMBAL_ET08A_UART_BAUD;
    huart6.Init.WordLength = UART_WORDLENGTH_8B;
    huart6.Init.StopBits = UART_STOPBITS_2;
    huart6.Init.Parity = UART_PARITY_EVEN;
    HAL_UART_Init(&huart6);
#endif
    RC_Init(remote_rx_buffer[0], remote_rx_buffer[1], REMOTE_RX_BUFFER_SIZE);
}

void remote_input_read(remote_input_t *sample)
{
    if (sample == 0)
        return;

    /* USART6 与 FreeRTOS 临界区的屏蔽优先级均为 5。 */
    taskENTER_CRITICAL();
    *sample = rc_ctrl;
    taskEXIT_CRITICAL();
}

uint8_t remote_control_is_error(void)
{
#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_VT03
    const uint8_t switch_error = rc_ctrl.rc.s[0] == 0 || rc_ctrl.rc.s[1] == 0;
#else
    const uint8_t switch_error = !rc_ctrl.valid;
#endif
    if (remote_control_abs(rc_ctrl.rc.ch[0]) > RC_CHANNEL_ERROR_LIMIT ||
        remote_control_abs(rc_ctrl.rc.ch[1]) > RC_CHANNEL_ERROR_LIMIT ||
        remote_control_abs(rc_ctrl.rc.ch[2]) > RC_CHANNEL_ERROR_LIMIT ||
        remote_control_abs(rc_ctrl.rc.ch[3]) > RC_CHANNEL_ERROR_LIMIT ||
        switch_error)
    {
        remote_control_reset_invalid_data();
        return 1u;
    }
    return 0u;
}

void remote_control_restart(void)
{
    RC_restart(REMOTE_RX_BUFFER_SIZE);
}

void remote_control_disable(void)
{
    RC_unable();
}

static void remote_control_accept_frame(const uint8_t *frame, uint16_t length)
{
    remote_input_t decoded;
    if (!remote_input_decode_frame(frame, length, HAL_GetTick(), &decoded))
        return;

    decoded.sequence = ++remote_rx_sequence;
    rc_ctrl = decoded;
    gimbal_remote_on_frame(&decoded);
}

void USART6_IRQHandler(void)
{
    if (huart6.Instance->SR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);
        return;
    }
    if (!(USART6->SR & UART_FLAG_IDLE))
        return;

    __HAL_UART_CLEAR_PEFLAG(&huart6);

    DMA_Stream_TypeDef *dma = hdma_usart6_rx.Instance;
    const uint8_t completed_buffer = (uint8_t)((dma->CR & DMA_SxCR_CT) != 0u);
    __HAL_DMA_DISABLE(&hdma_usart6_rx);
    const uint16_t received_length = (uint16_t)(REMOTE_RX_BUFFER_SIZE - dma->NDTR);
    dma->NDTR = REMOTE_RX_BUFFER_SIZE;

    /* 切换当前接收缓冲，之后处理已经完成的另一块缓冲。 */
    if (completed_buffer == 0u)
        dma->CR |= DMA_SxCR_CT;
    else
        dma->CR &= ~DMA_SxCR_CT;
    __HAL_DMA_ENABLE(&hdma_usart6_rx);

    remote_control_accept_frame(remote_rx_buffer[completed_buffer], received_length);
}
