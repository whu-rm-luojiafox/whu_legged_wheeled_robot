#include "shoot.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static motor_measure_t friction[2];

const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    assert(i < 2u);
    return &friction[i];
}

int main(void)
{
    gimbal_operator_input_t input = {0};
    const shoot_control_t *control;

    memset(&friction, 0, sizeof friction);
    shoot_init();

    input.friction_switch = 1u;
    control = shoot_step(&input, 0u);
    assert(control->fric_flag == 1u && control->shoot_mode == SHOOT_READY_FRIC);

    input.fire_trigger = 1u;
    control = shoot_step(&input, 0u);
    assert(control->shoot_mode == SHOOT_SINGLE);

    input.fire_trigger = 0u;
    control = shoot_step(&input, 0u);
    assert(control->shoot_mode == SHOOT_READY_FRIC);

    input.friction_switch = 0u;
    input.key_friction_toggle = 1u;
    control = shoot_step(&input, 0u);
    assert(control->fric_flag == 0u && control->shoot_mode == SHOOT_STOP);
    /* 同一周期的第二次射击调用不能再次消费同一个按下沿。 */
    control = shoot_step(&input, 0u);
    assert(control->fric_flag == 0u && control->shoot_mode == SHOOT_STOP);

    input.key_friction_toggle = 0u;
    input.friction_switch = 1u;
    control = shoot_step(&input, 0u);
    assert(control->fric_flag == 1u);

    input.auto_aim_enabled = 1u;
    control = shoot_step(&input, 0u);
    assert(control->shoot_mode == SHOOT_STOP);
    control = shoot_step(&input, 2u);
    assert(control->shoot_mode == SHOOT_STOP);

    puts("PASS shoot action edges, friction latch and self-aim gating");
    return 0;
}
