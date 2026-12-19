/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
 * @file    remote_control.c
 * @brief   遥控器处理，遥控器是通过类似SBUS的协议传输，利用DMA传输方式节约CPU
 *             资源，利用串口空闲中断来拉起处理函数，同时提供一些掉线重启DMA，串口
 *             的方式保证热插拔的稳定性。
 * @note    该任务是通过串口中断启动，不是freeRTOS任务
 * @history
 *  Version    Date            Author          Modification
 *  V1.0.0     Dec-26-2018     RM              1. done
 *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
 *
  ****************************(C) COPYRIGHT 2019 DJI****************************
 */

#include "remote_control.h"
#include "bsp_dma_handles.h"
#include "bsp_usart.h"
#include "crc8_crc16.h"
#include "detect_task.h"
#include "usart.h"
#include <string.h>

#define RC_CHANNEL_ERROR_LIMIT 700

/* 保留现有调试符号。DMA 交替写入两个接收缓冲区。 */
RC_ctrl_t rc_ctrl;
static uint8_t remote_rx_buffer[2][SBUS_RX_BUF_NUM];

static void remote_control_decode_frame(const volatile uint8_t *frame, RC_ctrl_t *decoded);

void remote_control_init(void)
{
    RC_Init(remote_rx_buffer[0], remote_rx_buffer[1], SBUS_RX_BUF_NUM);
}

const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

static void remote_control_reset_invalid_data(void)
{
    rc_ctrl.rc.ch[0] = 0;
    rc_ctrl.rc.ch[1] = 0;
    rc_ctrl.rc.ch[2] = 0;
    rc_ctrl.rc.ch[3] = 0;
    rc_ctrl.rc.ch[4] = 0;
    rc_ctrl.rc.s[0] = RC_SW_DOWN;
    rc_ctrl.rc.s[1] = RC_SW_DOWN;
    rc_ctrl.mouse.x = 0;
    rc_ctrl.mouse.y = 0;
    rc_ctrl.mouse.z = 0;
    rc_ctrl.mouse.press_l = 0;
    rc_ctrl.mouse.press_r = 0;
    rc_ctrl.key.v = 0;
}

static int16_t remote_control_abs(int16_t value)
{
    return value > 0 ? value : -value;
}

/* 掉线检测任务与底盘共用旧入口名。 */
uint8_t RC_data_is_error(void)
{
    if (remote_control_abs(rc_ctrl.rc.ch[0]) > RC_CHANNEL_ERROR_LIMIT ||
        remote_control_abs(rc_ctrl.rc.ch[1]) > RC_CHANNEL_ERROR_LIMIT ||
        remote_control_abs(rc_ctrl.rc.ch[2]) > RC_CHANNEL_ERROR_LIMIT ||
        remote_control_abs(rc_ctrl.rc.ch[3]) > RC_CHANNEL_ERROR_LIMIT ||
        rc_ctrl.rc.s[0] == 0 || rc_ctrl.rc.s[1] == 0)
    {
        remote_control_reset_invalid_data();
        return 1;
    }
    return 0;
}

void slove_RC_lost(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}

void slove_data_error(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}

static void remote_control_accept_frame(uint8_t *frame, uint16_t length)
{
    if (length == RC_FRAME_LENGTH && frame[0] == 0xA9 && frame[1] == 0x53 &&
        verify_CRC16_check_sum(frame, RC_FRAME_LENGTH))
    {
        remote_control_decode_frame(frame, &rc_ctrl);
        detect_hook(DBUS_TOE);
    }
}

void USART6_IRQHandler(void)
{
    if (huart6.Instance->SR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);
        return;
    }
    if (!(USART6->SR & UART_FLAG_IDLE))
    {
        return;
    }

    __HAL_UART_CLEAR_PEFLAG(&huart6);
    const uint8_t completed_buffer = (hdma_usart6_rx.Instance->CR & DMA_SxCR_CT) != 0u;
    __HAL_DMA_DISABLE(&hdma_usart6_rx);
    const uint16_t received_length = SBUS_RX_BUF_NUM - hdma_usart6_rx.Instance->NDTR;
    hdma_usart6_rx.Instance->NDTR = SBUS_RX_BUF_NUM;

    /* 先切换并恢复 DMA，再处理刚接收的缓冲区。 */
    if (completed_buffer == 0u)
    {
        hdma_usart6_rx.Instance->CR |= DMA_SxCR_CT;
    }
    else
    {
        DMA1_Stream1->CR &= ~DMA_SxCR_CT;
    }
    __HAL_DMA_ENABLE(&hdma_usart6_rx);
    remote_control_accept_frame(remote_rx_buffer[completed_buffer], received_length);
}

static void remote_control_decode_frame(const volatile uint8_t *frame, RC_ctrl_t *decoded)
{
    if (frame == NULL || decoded == NULL)
    {
        return;
    }

    /* 图传原有帧格式。先解包，再按原顺序校正摇杆中值。 */
    decoded->rc.ch[0] = (frame[2] | (frame[3] << 8)) & 0x07ff;
    decoded->rc.ch[1] = ((frame[3] >> 3) | (frame[4] << 5)) & 0x07ff;
    decoded->rc.ch[2] = ((frame[4] >> 6) | (frame[5] << 2) | (frame[6] << 10)) & 0x07ff;
    decoded->rc.ch[3] = ((frame[6] >> 1) | (frame[7] << 7)) & 0x07ff;
    decoded->rc.s[0] = ((frame[7] >> 4) & 0x0003);
    decoded->rc.s[1] = ((frame[7] >> 4) & 0x0004) >> 2;
    decoded->rc.s[2] = ((frame[7] >> 4) & 0x0008) >> 3;
    decoded->rc.s[3] = (frame[8] & 0x0001);
    decoded->rc.ch[4] = ((frame[8] >> 1) | (frame[9] << 7)) & 0x07ff;
    decoded->rc.s[4] = ((frame[9] >> 4) & 0x0001);

    /* 鼠标移动量、按键和键盘位图。 */
    decoded->mouse.x = frame[10] | (frame[11] << 8);
    decoded->mouse.y = frame[12] | (frame[13] << 8);
    decoded->mouse.z = frame[14] | (frame[15] << 8);
    decoded->mouse.press_l = (frame[16] & 0x0003);
    decoded->mouse.press_r = ((frame[16] >> 2) & 0x0003);
    decoded->mouse.press_m = ((frame[16] >> 4) & 0x0003);
    decoded->key.v = frame[17] | (frame[18] << 8);

    decoded->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    decoded->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    decoded->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    decoded->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    decoded->rc.ch[4] -= RC_CH_VALUE_OFFSET;
}

void sbus_to_usart1(uint8_t *sbus)
{
    static uint8_t usart_tx_buf[20];
    static uint8_t i = 0;
    usart_tx_buf[0] = 0xA6;
    memcpy(usart_tx_buf + 1, sbus, 18);
    for (i = 0, usart_tx_buf[19] = 0; i < 19; i++)
    {
        usart_tx_buf[19] += usart_tx_buf[i];
    }
    usart1_tx_dma_enable(usart_tx_buf, 20);
}
