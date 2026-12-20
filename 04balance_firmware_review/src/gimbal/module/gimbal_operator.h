#ifndef GIMBAL_OPERATOR_H
#define GIMBAL_OPERATOR_H

#include "remote_control.h"

/* 输入本拍解码结果。设备字段在这里转换为有名字的轴、键和拨杆，控制模块不再读键位。 */
typedef struct
{
    int16_t yaw_channel;
    int16_t pitch_channel;
    int16_t vx_channel;
    int16_t vy_channel;
    int16_t wz_channel;
    int16_t mouse_x;
    int16_t mouse_y;

    uint8_t mode_switch;
    uint8_t pause_switch;
    uint8_t left_switch;

    uint8_t key_forward, key_backward, key_left, key_right;
    uint8_t key_turn_left, key_turn_right, key_boost;
    uint8_t key_height_reset, key_height_up, key_height_down;
    uint8_t key_jump, key_climb, key_recovery, key_ui_init;
    uint8_t key_friction_toggle;
    uint8_t key_friction_speed_down, key_friction_speed_up;

    uint8_t mouse_left;
    uint8_t fire_trigger;
    uint8_t friction_switch;

    uint8_t command_enabled;
    uint8_t auto_aim_enabled;
    uint8_t valid;
} gimbal_operator_input_t;

typedef struct
{
    uint16_t previous_keys;
    uint8_t previous_pause_switch;
    uint8_t previous_mouse_right;
    uint8_t command_enabled;
    uint8_t auto_aim_enabled;
} gimbal_operator_state_t;

void gimbal_operator_state_reset(gimbal_operator_state_t *state);
void gimbal_operator_update(gimbal_operator_state_t *state, const remote_input_t *remote,
                            gimbal_operator_input_t *input);

#endif
