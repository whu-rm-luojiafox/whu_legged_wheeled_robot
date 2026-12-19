/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       remote_control.c
  * @brief      底盘 USART3 接收、帧校验和输入快照发布。
  * @note       该任务是通过串口中断启动，不是freeRTOS任务
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
  *
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "remote_control.h"
#include "bsp_dma_handles.h"
#include "bsp_rc.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "main.h"
#include "usart.h"

#define CHASSIS_REMOTE_FRAME_LENGTH 18u
#define CHASSIS_REMOTE_BUFFER_SIZE (2u * CHASSIS_REMOTE_FRAME_LENGTH)
#define RC_CHANNEL_ERROR_VALUE 700

remote_input_t rc_ctrl;
static uint8_t sbus_rx_buf[2][CHASSIS_REMOTE_BUFFER_SIZE];
static uint32_t remote_rx_sequence;

static int16_t RC_abs(int16_t value)
{
    return value > 0 ? value : (int16_t)-value;
}

static void remote_control_clear_invalid(void)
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
    RC_Init(sbus_rx_buf[0], sbus_rx_buf[1], CHASSIS_REMOTE_BUFFER_SIZE);
}

void remote_input_read(remote_input_t *sample)
{
    if (sample == 0)
        return;

    taskENTER_CRITICAL();
    *sample = rc_ctrl;
    taskEXIT_CRITICAL();
}

uint8_t remote_control_is_error(void)
{
    if (RC_abs(rc_ctrl.rc.ch[0]) > RC_CHANNEL_ERROR_VALUE ||
        RC_abs(rc_ctrl.rc.ch[1]) > RC_CHANNEL_ERROR_VALUE ||
        RC_abs(rc_ctrl.rc.ch[2]) > RC_CHANNEL_ERROR_VALUE ||
        RC_abs(rc_ctrl.rc.ch[3]) > RC_CHANNEL_ERROR_VALUE ||
        rc_ctrl.rc.s[0] == 0 || rc_ctrl.rc.s[1] == 0)
    {
        remote_control_clear_invalid();
        return 1u;
    }
    return 0u;
}

void remote_control_restart(void)
{
    RC_restart(CHASSIS_REMOTE_BUFFER_SIZE);
}

void remote_control_disable(void)
{
    RC_unable();
}

static uint8_t remote_control_decode(const uint8_t *sbus_buf, uint16_t length)
{
    if (sbus_buf == 0 || length != CHASSIS_REMOTE_FRAME_LENGTH)
        return 0u;

    remote_input_t sample = {0};
    sample.sample_ms = HAL_GetTick();
    sample.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                          REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD;
    sample.channel_mask = 0x1Fu;
    sample.switch_mask = 0x03u;
    sample.valid = 1u;
    sample.online = 1u;

    sample.rc.ch[0] = (int16_t)((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff);
    sample.rc.ch[1] = (int16_t)(((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff);
    sample.rc.ch[2] = (int16_t)(((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |
                                 (sbus_buf[4] << 10)) & 0x07ff);
    sample.rc.ch[3] = (int16_t)(((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff);
    sample.rc.s[0] = (uint8_t)((sbus_buf[5] >> 4) & 0x0003);
    sample.rc.s[1] = (uint8_t)(((sbus_buf[5] >> 4) & 0x000C) >> 2);
    sample.mouse.x = (int16_t)(sbus_buf[6] | (sbus_buf[7] << 8));
    sample.mouse.y = (int16_t)(sbus_buf[8] | (sbus_buf[9] << 8));
    sample.mouse.z = (int16_t)(sbus_buf[10] | (sbus_buf[11] << 8));
    sample.mouse.press_l = sbus_buf[12];
    sample.mouse.press_r = sbus_buf[13];
    sample.key.v = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    sample.rc.ch[4] = (int16_t)(sbus_buf[16] | (sbus_buf[17] << 8));

    sample.rc.ch[0] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[1] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[2] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[3] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[4] -= RC_CH_VALUE_OFFSET;

    sample.sequence = ++remote_rx_sequence;
    rc_ctrl = sample;
    return 1u;
}

/* 串口中断：维护 DMA 双缓冲，只处理完整帧。 */
void USART3_IRQHandler(void)
{
    if (huart3.Instance->SR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
        return;
    }
    if (!(USART3->SR & UART_FLAG_IDLE))
        return;

    __HAL_UART_CLEAR_PEFLAG(&huart3);

    DMA_Stream_TypeDef *dma = hdma_usart3_rx.Instance;
    const uint8_t completed_buffer = (uint8_t)((dma->CR & DMA_SxCR_CT) != 0u);
    __HAL_DMA_DISABLE(&hdma_usart3_rx);
    const uint16_t received_length = (uint16_t)(CHASSIS_REMOTE_BUFFER_SIZE - dma->NDTR);
    dma->NDTR = CHASSIS_REMOTE_BUFFER_SIZE;

    if (completed_buffer == 0u)
        dma->CR |= DMA_SxCR_CT;
    else
        dma->CR &= ~DMA_SxCR_CT;
    __HAL_DMA_ENABLE(&hdma_usart3_rx);

    if (remote_control_decode(sbus_rx_buf[completed_buffer], received_length))
        detect_hook(DBUS_TOE);
}
