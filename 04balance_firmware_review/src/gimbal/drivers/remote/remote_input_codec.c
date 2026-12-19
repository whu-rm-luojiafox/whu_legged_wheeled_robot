#include "remote_input_codec.h"
#include "crc8_crc16.h"

#define VT03_CHANNEL_COUNT 5u

static uint8_t et08a_switch_value(int16_t channel)
{
    if (channel <= -GIMBAL_ET08A_SWITCH_THRESHOLD)
        return 2u;
    if (channel >= GIMBAL_ET08A_SWITCH_THRESHOLD)
        return 0u;
    return 1u;
}

static int16_t et08a_channel(const uint8_t *payload, uint8_t index)
{
    const uint32_t bit = (uint32_t)index * 11u;
    const uint32_t byte = bit >> 3;
    const uint32_t shift = bit & 7u;
    uint32_t word = (uint32_t)payload[byte] | ((uint32_t)payload[byte + 1u] << 8);
    if (shift + 11u > 16u)
        word |= (uint32_t)payload[byte + 2u] << 16;
    return (int16_t)((word >> shift) & 0x07ffu) - (int16_t)GIMBAL_ET08A_CHANNEL_CENTER;
}

uint8_t remote_input_decode_vt03(const uint8_t *frame, uint16_t length, uint32_t now_ms,
                                 remote_input_t *decoded)
{
    if (frame == 0 || decoded == 0 || length != REMOTE_INPUT_VT03_FRAME_LENGTH ||
        frame[0] != 0xA9u || frame[1] != 0x53u ||
        !verify_CRC16_check_sum((uint8_t *)frame, REMOTE_INPUT_VT03_FRAME_LENGTH))
        return 0u;

    remote_input_t sample = {0};
    sample.sample_ms = now_ms;
    sample.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                          REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD;
    sample.channel_mask = (uint16_t)((1u << VT03_CHANNEL_COUNT) - 1u);
    sample.switch_mask = (uint8_t)((1u << VT03_CHANNEL_COUNT) - 1u);
    sample.valid = 1u;
    sample.online = 1u;

    sample.rc.ch[0] = (int16_t)((frame[2] | (frame[3] << 8)) & 0x07ff);
    sample.rc.ch[1] = (int16_t)(((frame[3] >> 3) | (frame[4] << 5)) & 0x07ff);
    sample.rc.ch[2] = (int16_t)(((frame[4] >> 6) | (frame[5] << 2) | (frame[6] << 10)) & 0x07ff);
    sample.rc.ch[3] = (int16_t)(((frame[6] >> 1) | (frame[7] << 7)) & 0x07ff);
    sample.rc.s[0] = (uint8_t)((frame[7] >> 4) & 0x0003);
    sample.rc.s[1] = (uint8_t)(((frame[7] >> 4) & 0x0004) >> 2);
    sample.rc.s[2] = (uint8_t)(((frame[7] >> 4) & 0x0008) >> 3);
    sample.rc.s[3] = (uint8_t)((frame[8] & 0x0001));
    sample.rc.ch[4] = (int16_t)(((frame[8] >> 1) | (frame[9] << 7)) & 0x07ff);
    sample.rc.s[4] = (uint8_t)((frame[9] >> 4) & 0x0001);

    sample.mouse.x = (int16_t)(frame[10] | (frame[11] << 8));
    sample.mouse.y = (int16_t)(frame[12] | (frame[13] << 8));
    sample.mouse.z = (int16_t)(frame[14] | (frame[15] << 8));
    sample.mouse.press_l = (uint8_t)(frame[16] & 0x0003);
    sample.mouse.press_r = (uint8_t)((frame[16] >> 2) & 0x0003);
    sample.mouse.press_m = (uint8_t)((frame[16] >> 4) & 0x0003);
    sample.key.v = (uint16_t)(frame[17] | (frame[18] << 8));

    sample.rc.ch[0] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[1] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[2] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[3] -= RC_CH_VALUE_OFFSET;
    sample.rc.ch[4] -= RC_CH_VALUE_OFFSET;

    *decoded = sample;
    return 1u;
}

uint8_t remote_input_decode_et08a(const uint8_t *frame, uint16_t length, uint32_t now_ms,
                                  remote_input_t *decoded)
{
    if (frame == 0 || decoded == 0 || length != REMOTE_INPUT_ET08A_FRAME_LENGTH ||
        frame[0] != 0x0Fu || frame[24] != 0x00u)
        return 0u;

    remote_input_t sample = {0};
    sample.sample_ms = now_ms;
    sample.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES;
    sample.channel_mask = (uint16_t)((1u << GIMBAL_ET08A_CHANNEL_COUNT) - 1u);
    sample.switch_mask = 0x0Fu;
    sample.valid = (uint8_t)((frame[23] & 0x0Cu) == 0u); /* 帧丢失或失控时不可用。 */
    sample.online = 1u;

    const uint8_t *payload = frame + 1;
    for (uint8_t i = 0; i < REMOTE_INPUT_CHANNEL_COUNT; ++i)
        sample.rc.ch[i] = et08a_channel(payload, i);

    sample.rc.s[0] = et08a_switch_value(sample.rc.ch[GIMBAL_ET08A_MODE_CHANNEL]);
    sample.rc.s[1] = et08a_switch_value(sample.rc.ch[GIMBAL_ET08A_PAUSE_CHANNEL]);
    sample.rc.s[2] = et08a_switch_value(sample.rc.ch[GIMBAL_ET08A_LEFT_CHANNEL]);
    sample.rc.s[3] = et08a_switch_value(sample.rc.ch[GIMBAL_ET08A_AUX_CHANNEL]);

    *decoded = sample;
    return 1u;
}

uint8_t remote_input_decode_frame(const uint8_t *frame, uint16_t length, uint32_t now_ms,
                                  remote_input_t *decoded)
{
#if GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_VT03
    return remote_input_decode_vt03(frame, length, now_ms, decoded);
#elif GIMBAL_REMOTE_DEVICE == GIMBAL_REMOTE_DEVICE_ET08A
    return remote_input_decode_et08a(frame, length, now_ms, decoded);
#else
#error "Unknown GIMBAL_REMOTE_DEVICE"
#endif
}
