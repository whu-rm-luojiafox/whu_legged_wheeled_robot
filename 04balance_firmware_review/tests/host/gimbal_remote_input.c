#include "remote_input_codec.h"
#include "crc8_crc16.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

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

static void append_vt03_switches(uint8_t *payload)
{
    put_bits(payload, 44u, 1u, 2u); /* s[0] */
    put_bits(payload, 46u, 1u, 1u); /* s[1] */
    put_bits(payload, 47u, 1u, 1u); /* s[2] */
    put_bits(payload, 48u, 1u, 1u); /* s[3] */
    put_bits(payload, 60u, 1u, 1u); /* s[4] */
}

static void test_vt03(void)
{
    uint8_t frame[REMOTE_INPUT_VT03_FRAME_LENGTH] = {0};
    remote_input_t input;
    const int16_t raw_channels[5] = {1124, 824, 1324, 624, 1524};
    const int16_t expected[5] = {100, -200, 300, -400, 500};

    frame[0] = 0xA9;
    frame[1] = 0x53;
    for (unsigned i = 0; i < 4u; ++i)
        put_bits(frame + 2, i * 11u, (unsigned)raw_channels[i], 11u);
    append_vt03_switches(frame + 2);
    put_bits(frame + 2, 49u, (unsigned)raw_channels[4], 11u);
    frame[10] = 0x7b;
    frame[11] = 0x00;
    frame[12] = 0x38;
    frame[13] = 0xfe;
    frame[14] = 0x15;
    frame[15] = 0x03;
    frame[16] = 0x01 | (2u << 2) | (1u << 4);
    frame[17] = 0x34;
    frame[18] = 0x12;
    append_CRC16_check_sum(frame, sizeof frame);

    assert(remote_input_decode_frame(frame, sizeof frame, 1234u, &input));
    assert(input.sample_ms == 1234u && input.sequence == 0u);
    assert(input.valid && input.online);
    assert(input.capabilities == (REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                                  REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD));
    assert(input.channel_mask == 0x1Fu && input.switch_mask == 0x1Fu);
    for (unsigned i = 0; i < 5u; ++i)
        assert(input.rc.ch[i] == expected[i]);
    assert(input.rc.s[0] == 1u && input.rc.s[1] == 1u && input.rc.s[2] == 1u);
    assert(input.rc.s[3] == 1u && input.rc.s[4] == 1u);
    assert(input.mouse.x == 123 && input.mouse.y == -456 && input.mouse.z == 789);
    assert(input.mouse.press_l == 1u && input.mouse.press_r == 2u && input.mouse.press_m == 1u);
    assert(input.key.v == 0x1234u);

    uint8_t bad_crc[sizeof frame];
    memcpy(bad_crc, frame, sizeof frame);
    bad_crc[sizeof frame - 1u] ^= 0x01u;
    remote_input_t unchanged = input;
    assert(!remote_input_decode_vt03(bad_crc, sizeof bad_crc, 2000u, &input));
    assert(memcmp(&input, &unchanged, sizeof input) == 0);
    assert(!remote_input_decode_vt03(frame, sizeof frame - 1u, 2000u, &input));
}

static void set_et08a_channel(uint8_t *frame, unsigned index, unsigned raw)
{
    put_bits(frame + 1, index * 11u, raw, 11u);
}

static void test_et08a(void)
{
    uint8_t frame[REMOTE_INPUT_ET08A_FRAME_LENGTH] = {0};
    remote_input_t input;
    frame[0] = 0x0Fu;
    frame[24] = 0x00u;
    for (unsigned i = 0; i < 16u; ++i)
        set_et08a_channel(frame, i, (unsigned)GIMBAL_ET08A_CHANNEL_CENTER + (i * 17u));
    set_et08a_channel(frame, GIMBAL_ET08A_MODE_CHANNEL, 2047u);
    set_et08a_channel(frame, GIMBAL_ET08A_PAUSE_CHANNEL, 0u);
    set_et08a_channel(frame, GIMBAL_ET08A_LEFT_CHANNEL, 1024u);
    set_et08a_channel(frame, GIMBAL_ET08A_AUX_CHANNEL, 0u);

    assert(remote_input_decode_et08a(frame, sizeof frame, 55u, &input));
    assert(input.sample_ms == 55u && input.valid && input.online);
    assert(input.capabilities == (REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES));
    assert(input.channel_mask == (uint16_t)((1u << GIMBAL_ET08A_CHANNEL_COUNT) - 1u));
    assert(input.switch_mask == 0x0Fu);
    assert(!(input.capabilities & (REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD)));
    assert(input.mouse.x == 0 && input.key.v == 0u);
    assert(input.rc.ch[0] == 0 && input.rc.ch[8] == 8 * 17);
    assert(input.rc.s[0] == 0u && input.rc.s[1] == 2u && input.rc.s[2] == 1u);
    assert(input.rc.s[3] == 2u && input.rc.s[4] == 0u);

    frame[23] = 0x08u; /* failsafe */
    assert(remote_input_decode_et08a(frame, sizeof frame, 60u, &input));
    assert(!input.valid && input.online);
    frame[23] = 0x04u; /* frame lost */
    assert(remote_input_decode_et08a(frame, sizeof frame, 61u, &input));
    assert(!input.valid && input.online);

    frame[0] = 0x00u;
    assert(!remote_input_decode_et08a(frame, sizeof frame, 62u, &input));
    frame[0] = 0x0Fu;
    frame[24] = 0x01u;
    assert(!remote_input_decode_et08a(frame, sizeof frame, 62u, &input));
    assert(!remote_input_decode_et08a(frame, sizeof frame - 1u, 62u, &input));
}

int main(void)
{
    test_vt03();
    test_et08a();
    puts("PASS VT03 and ET08A frame codecs, capability masks and failsafe handling");
}
