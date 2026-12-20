#include "gimbal_operator.h"
#include "gimbal_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static remote_input_t base_remote(void)
{
    remote_input_t remote = {0};
    remote.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                          REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD;
    remote.channel_mask = 0x1Fu;
    remote.switch_mask = 0x1Fu;
    remote.valid = 1u;
    remote.online = 1u;
    return remote;
}

int main(void)
{
    gimbal_operator_state_t state;
    gimbal_operator_input_t input;
    remote_input_t remote = base_remote();

    gimbal_operator_state_reset(&state);
    assert(state.command_enabled == 1u && state.auto_aim_enabled == 0u);

    remote.rc.ch[YAW_CHANNEL] = 55;
    remote.rc.ch[PITCH_CHANNEL] = -66;
    remote.rc.ch[CHASSIS_X_CHANNEL] = 77;
    remote.rc.ch[CHASSIS_Y_CHANNEL] = -88;
    remote.rc.ch[CHASSIS_WZ_CHANNEL] = 99;
    remote.mouse.x = 111;
    remote.mouse.y = -222;
    remote.mouse.press_l = 1u;
    remote.rc.s[GIMBAL_MODE_CHANNEL] = 1u;
    remote.rc.s[GIMBAL_RC_PAUSE_BUTTON] = 1u;
    remote.rc.s[GIMBAL_RC_LEFT_BUTTON] = 2u;
    remote.rc.s[GIMBAL_RC_FRICTION_SWITCH] = 1u;
    remote.rc.s[GIMBAL_RC_FIRE_SWITCH] = 1u;
    remote.key.v = KEY_PRESSED_OFFSET_W | KEY_PRESSED_OFFSET_SHIFT | KEY_PRESSED_OFFSET_G |
                   KEY_PRESSED_OFFSET_F | KEY_PRESSED_OFFSET_R | KEY_PRESSED_OFFSET_V |
                   KEY_PRESSED_OFFSET_B | KEY_PRESSED_OFFSET_Q | KEY_PRESSED_OFFSET_E |
                   KEY_PRESSED_OFFSET_Z | KEY_PRESSED_OFFSET_X | KEY_PRESSED_OFFSET_C;

    gimbal_operator_update(&state, &remote, &input);
    assert(input.valid && input.command_enabled && input.auto_aim_enabled);
    assert(input.yaw_channel == 55 && input.pitch_channel == -66);
    assert(input.vx_channel == 77 && input.vy_channel == -88 && input.wz_channel == 99);
    assert(input.mouse_x == 111 && input.mouse_y == -222);
    assert(input.mode_switch == 1u && input.pause_switch == 1u && input.left_switch == 2u);
    assert(input.key_forward && input.key_boost && input.key_jump && input.key_climb);
    assert(input.key_recovery && input.key_ui_init && input.key_friction_toggle);
    assert(input.key_friction_speed_down && input.key_friction_speed_up);
    assert(input.key_height_reset && input.key_height_up && input.key_height_down);
    assert(input.mouse_left && input.fire_trigger && input.friction_switch);

    /* 按住不重复切换，松开后再次按下才产生新的锁存变化。 */
    gimbal_operator_update(&state, &remote, &input);
    assert(input.command_enabled && input.auto_aim_enabled);
    remote.key.v = KEY_PRESSED_OFFSET_CTRL;
    remote.rc.s[GIMBAL_RC_PAUSE_BUTTON] = 0u;
    gimbal_operator_update(&state, &remote, &input);
    assert(!input.command_enabled && input.auto_aim_enabled);
    gimbal_operator_update(&state, &remote, &input);
    assert(!input.command_enabled && input.auto_aim_enabled);
    remote.key.v = 0u;
    gimbal_operator_update(&state, &remote, &input);
    remote.key.v = KEY_PRESSED_OFFSET_CTRL;
    gimbal_operator_update(&state, &remote, &input);
    assert(input.command_enabled);

    /* 右键按下和松开各切换一次，暂停拨杆只在上升沿切换。 */
    remote.key.v = 0u;
    remote.mouse.press_r = 1u;
    gimbal_operator_update(&state, &remote, &input);
    assert(!input.auto_aim_enabled);
    remote.mouse.press_r = 0u;
    gimbal_operator_update(&state, &remote, &input);
    assert(input.auto_aim_enabled);
    remote.rc.s[GIMBAL_RC_PAUSE_BUTTON] = 1u;
    gimbal_operator_update(&state, &remote, &input);
    assert(!input.auto_aim_enabled);

    /* 无键鼠、只有四个拨杆的设备：缺失能力不产生动作，也不伪造按下沿。 */
    remote = base_remote();
    remote.switch_mask = 0x0Fu;
    remote.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES;
    remote.rc.s[GIMBAL_RC_FRICTION_SWITCH] = 1u;
    remote.rc.s[GIMBAL_RC_FIRE_SWITCH] = 1u;
    remote.mouse.press_l = 1u;
    remote.mouse.press_r = 1u;
    remote.key.v = 0xffffu;
    gimbal_operator_update(&state, &remote, &input);
    assert(input.valid);
    assert(!input.key_forward && !input.key_jump && !input.key_friction_toggle);
    assert(!input.mouse_left && !input.fire_trigger && input.friction_switch);
    assert(input.command_enabled && !input.auto_aim_enabled);

    remote.valid = 0u;
    gimbal_operator_update(&state, &remote, &input);
    assert(!input.valid);
    assert(input.command_enabled == state.command_enabled);
    assert(input.auto_aim_enabled == state.auto_aim_enabled);

    puts("PASS gimbal operator key/mouse mapping, latched edges and missing controls");
    return 0;
}
