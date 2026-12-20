#include "gimbal_operator.h"
#include "gimbal_config.h"

static uint8_t gimbal_operator_switch(const remote_input_t *remote, uint8_t channel)
{
    if (channel >= REMOTE_INPUT_SWITCH_COUNT ||
        (remote->switch_mask & (uint8_t)(1u << channel)) == 0u)
        return 0u;
    return remote->rc.s[channel];
}

static int16_t gimbal_operator_channel(const remote_input_t *remote, uint8_t channel)
{
    if (channel >= REMOTE_INPUT_CHANNEL_COUNT ||
        (remote->channel_mask & (uint16_t)(1u << channel)) == 0u)
        return 0;
    return remote->rc.ch[channel];
}

static uint8_t gimbal_operator_key(uint16_t keys, uint16_t mask)
{
    return (keys & mask) != 0u;
}

void gimbal_operator_state_reset(gimbal_operator_state_t *state)
{
    if (state == 0)
        return;
    *state = (gimbal_operator_state_t){.command_enabled = 1u};
}

void gimbal_operator_update(gimbal_operator_state_t *state, const remote_input_t *remote,
                            gimbal_operator_input_t *input)
{
    if (state == 0 || remote == 0 || input == 0)
        return;

    *input = (gimbal_operator_input_t){0};
    input->command_enabled = state->command_enabled;
    input->auto_aim_enabled = state->auto_aim_enabled;
    if (!remote->online || !remote->valid)
        return;

    input->valid = 1u;
    input->yaw_channel = gimbal_operator_channel(remote, YAW_CHANNEL);
    input->pitch_channel = gimbal_operator_channel(remote, PITCH_CHANNEL);
    input->vx_channel = gimbal_operator_channel(remote, CHASSIS_X_CHANNEL);
    input->vy_channel = gimbal_operator_channel(remote, CHASSIS_Y_CHANNEL);
    input->wz_channel = gimbal_operator_channel(remote, CHASSIS_WZ_CHANNEL);

    const uint8_t has_mouse = (remote->capabilities & REMOTE_INPUT_CAP_MOUSE) != 0u;
    input->mouse_x = has_mouse ? remote->mouse.x : 0;
    input->mouse_y = has_mouse ? remote->mouse.y : 0;

    input->mode_switch = gimbal_operator_switch(remote, GIMBAL_MODE_CHANNEL);
    input->pause_switch = gimbal_operator_switch(remote, GIMBAL_RC_PAUSE_BUTTON);
    input->left_switch = gimbal_operator_switch(remote, GIMBAL_RC_LEFT_BUTTON);

    const uint16_t keys =
        (remote->capabilities & REMOTE_INPUT_CAP_KEYBOARD) != 0u ? remote->key.v : 0u;
    input->key_forward = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_W);
    input->key_backward = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_S);
    input->key_left = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_A);
    input->key_right = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_D);
    input->key_turn_left = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_Q);
    input->key_turn_right = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_E);
    input->key_boost = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_SHIFT);
    input->key_height_reset = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_Z);
    input->key_height_up = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_X);
    input->key_height_down = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_C);
    input->key_jump = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_G);
    input->key_climb = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_F);
    input->key_recovery = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_R);
    input->key_ui_init = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_V);
    input->key_friction_toggle = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_B);
    input->key_friction_speed_down = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_Q);
    input->key_friction_speed_up = gimbal_operator_key(keys, KEY_PRESSED_OFFSET_E);

    input->mouse_left = has_mouse && remote->mouse.press_l != 0u;
    input->fire_trigger = gimbal_operator_switch(remote, GIMBAL_RC_FIRE_SWITCH) == 1u;
    input->friction_switch = gimbal_operator_switch(remote, GIMBAL_RC_FRICTION_SWITCH) == 1u;

    const uint8_t aim_button_rising =
        input->pause_switch == 1u && state->previous_pause_switch != 1u;
    const uint8_t right = has_mouse ? remote->mouse.press_r : 0u;
    const uint8_t aim_mouse_edge =
        (right == 1u && state->previous_mouse_right == 0u) ||
        (right == 0u && state->previous_mouse_right == 1u);
    if ((keys & KEY_PRESSED_OFFSET_CTRL) != 0u &&
        (state->previous_keys & KEY_PRESSED_OFFSET_CTRL) == 0u)
        state->command_enabled = !state->command_enabled;
    if (aim_button_rising || aim_mouse_edge)
        state->auto_aim_enabled = !state->auto_aim_enabled;

    input->command_enabled = state->command_enabled;
    input->auto_aim_enabled = state->auto_aim_enabled;
    state->previous_keys = keys;
    state->previous_pause_switch = input->pause_switch;
    state->previous_mouse_right = right;
}
