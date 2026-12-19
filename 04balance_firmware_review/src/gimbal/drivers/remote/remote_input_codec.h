#ifndef REMOTE_INPUT_CODEC_H
#define REMOTE_INPUT_CODEC_H

#include "remote_control.h"
#include "gimbal_config.h"

#define REMOTE_INPUT_VT03_FRAME_LENGTH 21u
#define REMOTE_INPUT_ET08A_FRAME_LENGTH 25u

#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_VT03
#define REMOTE_INPUT_RX_FRAME_LENGTH REMOTE_INPUT_VT03_FRAME_LENGTH
#elif GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_ET08A
#define REMOTE_INPUT_RX_FRAME_LENGTH REMOTE_INPUT_ET08A_FRAME_LENGTH
#else
#error "Unknown GIMBAL_REMOTE_DEVICE"
#endif

/* 返回 1 表示帧结构可接受；valid 字段另行表示本帧是否可用于控制。 */
uint8_t remote_input_decode_frame(const uint8_t *frame, uint16_t length, uint32_t now_ms,
                                  remote_input_t *decoded);
uint8_t remote_input_decode_vt03(const uint8_t *frame, uint16_t length, uint32_t now_ms,
                                 remote_input_t *decoded);
uint8_t remote_input_decode_et08a(const uint8_t *frame, uint16_t length, uint32_t now_ms,
                                  remote_input_t *decoded);

#endif
