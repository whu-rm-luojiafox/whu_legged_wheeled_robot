#ifndef CHASSIS_COMMAND_H
#define CHASSIS_COMMAND_H

#include "robot_link_types.h"

/* 中断拥有原始帧，控制任务只消费每拍固定的运动指令。 */
typedef struct
{
    float vx_set, vy_set, wz_set, high_set;
    RC_chassis_mode_e chassis_mode;
    uint8_t jump_flag, climb_flag, recovery_flag, auto_flag;
} chassis_command_t;

typedef struct
{
    uint32_t sequence, last_valid_ms, age_ms, invalid_frames, timeout_events;
    uint8_t seen, fresh, operator_motion_inhibited;
} chassis_link_status_t;

typedef enum
{
    CHASSIS_MOTION_LINK_UNAVAILABLE = 0,
    CHASSIS_MOTION_LINK_READY,
    CHASSIS_MOTION_LINK_OPERATOR_INHIBITED
} chassis_motion_link_e;

static inline chassis_motion_link_e chassis_command_motion_link(const chassis_link_status_t *status)
{
    if (!status->fresh)
        return CHASSIS_MOTION_LINK_UNAVAILABLE;
    return status->operator_motion_inhibited ? CHASSIS_MOTION_LINK_OPERATOR_INHIBITED : CHASSIS_MOTION_LINK_READY;
}

static inline uint8_t chassis_command_motion_ready(const chassis_link_status_t *status)
{
    return chassis_command_motion_link(status) == CHASSIS_MOTION_LINK_READY;
}

void chassis_command_update(chassis_command_t *command, chassis_link_status_t *status,
                            const chassis_data_t *frame, uint32_t sequence, uint32_t received_ms,
                            uint32_t now_ms);

#endif
