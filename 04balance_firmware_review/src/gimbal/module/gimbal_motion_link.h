#ifndef GIMBAL_MOTION_LINK_H
#define GIMBAL_MOTION_LINK_H

#include "robot_link_types.h"

enum
{
    GIMBAL_MOTION_NO_INPUT = 1u << 0,
    GIMBAL_MOTION_INPUT_STALE = 1u << 1,
    GIMBAL_MOTION_INPUT_INVALID = 1u << 2,
    GIMBAL_MOTION_WAIT_NEUTRAL = 1u << 3,
    GIMBAL_MOTION_COMMAND_INVALID = 1u << 4,
    GIMBAL_MOTION_SNAPSHOT_STALE = 1u << 5,
    GIMBAL_MOTION_INPUT_CHANGED = 1u << 6,
    GIMBAL_MOTION_NO_PUBLICATION = 1u << 7
};

typedef struct
{
    uint32_t received_ms, fault_sequence, sample_sequence;
    uint8_t seen, valid, neutral;
} gimbal_motion_input_t;

typedef struct
{
    float vx_m_s, vy_m_s, wz_rad_s, height_m;
    RC_chassis_mode_e mode;
    uint8_t jump, climb, recovery, blockers, input_seen;
    uint32_t input_ms, fault_sequence;
} gimbal_motion_snapshot_t;

typedef struct
{
    float hold_height_m;
    RC_chassis_mode_e hold_mode;
    uint32_t fault_sequence;
    uint8_t ready;
} gimbal_motion_guard_t;

gimbal_motion_input_t gimbal_motion_observe(gimbal_motion_input_t previous, uint8_t valid, uint8_t neutral,
                                           uint32_t now_ms);
/* 仅根据输入样本本身判断未收到、过期或无效。 */
uint8_t gimbal_motion_input_blockers(gimbal_motion_input_t input, uint32_t now_ms);
gimbal_motion_snapshot_t gimbal_motion_update(gimbal_motion_guard_t *guard, const chassis_data_t *command,
                                              gimbal_motion_input_t input, uint32_t now_ms);
/* Apply only the locomotion fields of the existing wire frame. */
uint8_t gimbal_motion_apply(chassis_data_t *frame, const gimbal_motion_snapshot_t *motion,
                            gimbal_motion_input_t input, uint32_t now_ms);

#endif
