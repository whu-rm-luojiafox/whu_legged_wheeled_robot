#ifndef ROBOT_LINK_FRAMES_H
#define ROBOT_LINK_FRAMES_H
#include "robot_link_types.h"

#define ROBOT_LINK_SOF1 0xAAu
#define ROBOT_LINK_SOF2 0xFFu

typedef struct
{
    uint8_t sof1;
    uint8_t sof2;
} frameHeader;

/* 链路层 CRC16-CCITT。两板必须使用同一算法；只覆盖载荷，不覆盖帧头本身。 */
static inline uint16_t robot_link_crc16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFu;
    while (length-- > 0u)
    {
        crc ^= (uint16_t)((uint16_t)*data++ << 8);
        for (uint8_t bit = 0; bit < 8u; ++bit)
        {
            if (crc & 0x8000u)
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* 校验字段占用原有对齐空隙，命令帧仍为 52 字节，裁判帧仍为 8 字节。
 * 旧固件在该位置写入零填充，不能通过新版校验，因此必须双板同时升级。 */
typedef struct
{
    frameHeader header;
    uint16_t checksum;
    union
    {
        chassis_data_t command;
        /* Compatibility names retained for existing UI/debug expressions. */
        chassis_data_t receive_chassis_data;
        chassis_data_t send_chassis_data;
    };
} robot_command_frame_t;

typedef struct
{
    frameHeader header;
    uint16_t checksum;
    float shoot_speed;
} robot_referee_frame_t;

static inline uint16_t robot_link_command_checksum(const chassis_data_t *command)
{
    return robot_link_crc16((const uint8_t *)command, (uint32_t)sizeof *command);
}

static inline void robot_link_command_frame_seal(robot_command_frame_t *frame)
{
    frame->checksum = robot_link_command_checksum(&frame->command);
}

static inline bool_t robot_link_command_frame_valid(const robot_command_frame_t *frame)
{
    return (bool_t)(frame->checksum == robot_link_command_checksum(&frame->command));
}

static inline uint16_t robot_link_referee_checksum(float shoot_speed)
{
    return robot_link_crc16((const uint8_t *)&shoot_speed, (uint32_t)sizeof shoot_speed);
}

static inline void robot_link_referee_frame_seal(robot_referee_frame_t *frame)
{
    frame->checksum = robot_link_referee_checksum(frame->shoot_speed);
}

static inline bool_t robot_link_referee_frame_valid(const robot_referee_frame_t *frame)
{
    return (bool_t)(frame->checksum == robot_link_referee_checksum(frame->shoot_speed));
}

typedef robot_command_frame_t uart_data_t;
typedef robot_referee_frame_t referee_data_t;
#endif
