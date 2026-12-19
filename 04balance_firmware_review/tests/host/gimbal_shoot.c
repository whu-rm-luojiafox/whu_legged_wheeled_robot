#include "shoot.h"
#include "self_aim.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static motor_measure_t friction[2];
static InputData aim_data;

const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    assert(i < 2u);
    return &friction[i];
}

InputData *get_selfaim_data(void)
{
    return &aim_data;
}

static remote_input_t base_remote(void)
{
    remote_input_t remote = {0};
    remote.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                          REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD;
    remote.channel_mask = 0x1Fu;
    remote.switch_mask = 0x1Fu;
    remote.valid = 1u;
    remote.online = 1u;
    remote.rc.s[3] = 1u;
    remote.rc.s[4] = 1u;
    return remote;
}

int main(void)
{
    remote_input_t remote = base_remote();
    const shoot_control_t *control;

    memset(&friction, 0, sizeof friction);
    memset(&aim_data, 0, sizeof aim_data);
    shoot_Init();

    control = shoot_control_loop(&remote, 0u);
    assert(control->press_fric == 1u && control->press_shoot == 1u);
    assert(control->fric_flag == 1u);

    /* ET08A 只有 4 个拨杆：s[3] 存在但 s[4] 不存在，不能用 0 值伪造射击按下。 */
    shoot_Init();
    remote = base_remote();
    remote.switch_mask = 0x0Fu;
    remote.rc.s[3] = 1u;
    remote.rc.s[4] = 1u;
    control = shoot_control_loop(&remote, 0u);
    assert(control->press_fric == 1u && control->press_shoot == 0u);
    assert(control->fric_flag == 0u);

    puts("PASS shoot input masks and persistent friction state");
    return 0;
}
