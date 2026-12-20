#include "robot_link_rx.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static robot_rx_frame_t make_frame(void)
{
    robot_rx_frame_t frame = {0};
    frame.header.sof1 = ROBOT_LINK_SOF1;
    frame.header.sof2 = ROBOT_LINK_SOF2;
#if defined(ROBOT_BOARD_CHASSIS)
    for (size_t i = 0; i < sizeof frame.command; ++i)
        ((uint8_t *)&frame.command)[i] = (uint8_t)(i * 7u + 3u);
    robot_link_command_frame_seal(&frame);
#else
    frame.shoot_speed = 19.5f;
    robot_link_referee_frame_seal(&frame);
#endif
    return frame;
}

static uint8_t feed(robot_link_rx_t *rx, const robot_rx_frame_t *frame, robot_rx_frame_t *out)
{
    const uint8_t *bytes = (const uint8_t *)frame;
    uint8_t complete = 0u;
    for (size_t i = 0; i < sizeof *frame; ++i)
    {
        complete = robot_link_rx_push(rx, bytes[i], out);
        if (i + 1u != sizeof *frame)
            assert(!complete);
    }
    return complete;
}

int main(void)
{
    assert(robot_link_crc16((const uint8_t *)"123456789", 9u) == 0x29B1u);
    robot_link_rx_t rx = {0};
    robot_rx_frame_t frame = {0};
    const robot_rx_frame_t valid = make_frame();
    const size_t frame_size = sizeof frame;

#if defined(ROBOT_BOARD_CHASSIS)
    assert(frame_size == 52u);
#else
    assert(frame_size == 8u);
#endif

    assert(!robot_link_rx_push(&rx, 0xaa, &frame));
    assert(!robot_link_rx_push(&rx, 0xaa, &frame));
    assert(!robot_link_rx_push(&rx, 0xff, &frame));
    assert(rx.used == 0u);

    assert(feed(&rx, &valid, &frame));
    assert(memcmp(&frame, &valid, sizeof frame) == 0);
    assert(rx.used == 0u && rx.checksum_errors == 0u);

    robot_rx_frame_t corrupt = valid;
#if defined(ROBOT_BOARD_CHASSIS)
    uint8_t *payload = (uint8_t *)&corrupt.command;
#else
    uint8_t *payload = (uint8_t *)&corrupt.shoot_speed;
#endif
    payload[0] ^= 0x5au;
    robot_rx_frame_t rejected = {0};
    robot_link_rx_t bad_rx = {0};
    assert(!feed(&bad_rx, &corrupt, &rejected));
    assert(bad_rx.checksum_errors == 1u);
    assert(rejected.header.sof1 == 0u && rejected.header.sof2 == 0u);

    printf("PASS UART %u bytes with payload CRC and resync\n", (unsigned)frame_size);
    return 0;
}
