#include "shoot.h"
#include "user_lib.h"

static shoot_control_t shoot_control;

static const fp32 friction_speed_pid[3] = {FRICTION_SPEED_PID_KP, FRICTION_SPEED_PID_KI,
                                            FRICTION_SPEED_PID_KD};
static const fp32 friction_current_pid[3] = {FRICTION_CURRENT_PID_KP, FRICTION_CURRENT_PID_KI,
                                              FRICTION_CURRENT_PID_KD};

static void shoot_update_input(const gimbal_operator_input_t *input)
{
    shoot_control.last_fire_left = shoot_control.fire_left;
    shoot_control.last_fire_trigger = shoot_control.fire_trigger;
    shoot_control.last_friction_switch = shoot_control.friction_switch;
    shoot_control.last_key_friction_toggle = shoot_control.key_friction_toggle;
    shoot_control.last_friction_speed_down = shoot_control.friction_speed_down;
    shoot_control.last_friction_speed_up = shoot_control.friction_speed_up;

    shoot_control.fire_left = input->mouse_left;
    shoot_control.fire_trigger = input->fire_trigger;
    shoot_control.friction_switch = input->friction_switch;
    shoot_control.key_friction_toggle = input->key_friction_toggle;
    shoot_control.friction_speed_down = input->key_friction_speed_down;
    shoot_control.friction_speed_up = input->key_friction_speed_up;
}

static void shoot_filter_speed(void)
{
    shoot_control.friction_left_last_speed = shoot_control.friction_left_speed;
    shoot_control.friction_right_last_speed = shoot_control.friction_right_speed;
    shoot_control.friction_left_speed =
        0.5f * shoot_control.friction_motor_measure[0]->speed_rpm +
        0.5f * shoot_control.friction_left_last_speed;
    shoot_control.friction_right_speed =
        0.5f * shoot_control.friction_motor_measure[1]->speed_rpm +
        0.5f * shoot_control.friction_right_last_speed;
    shoot_control.friction_left_speed =
        fp32_constrain(shoot_control.friction_left_speed, -10000, 10000);
    shoot_control.friction_right_speed =
        fp32_constrain(shoot_control.friction_right_speed, -10000, 10000);
}

static void shoot_update_mode(const gimbal_operator_input_t *input, uint8_t self_aim_mode)
{
    const uint8_t friction_toggle =
        (shoot_control.friction_switch && !shoot_control.last_friction_switch) ||
        (shoot_control.key_friction_toggle && !shoot_control.last_key_friction_toggle);
    if (friction_toggle)
    {
        shoot_control.fric_flag = !shoot_control.fric_flag;
        shoot_control.continue_flag = 0;
        shoot_control.shoot_mode = shoot_control.fric_flag ? SHOOT_READY_FRIC : SHOOT_STOP;
    }

    if (!shoot_control.fric_flag)
        return;

    if (shoot_control.fire_trigger || (shoot_control.fire_left && shoot_control.last_fire_left))
        shoot_control.shoot_mode = SHOOT_SINGLE;

    if (shoot_control.fire_trigger ||
        (shoot_control.fire_left && shoot_control.last_fire_left && shoot_control.continue_flag == 0))
    {
        ++shoot_control.time_cnt;
        if (shoot_control.time_cnt > 23)
        {
            shoot_control.continue_flag = 1;
            shoot_control.time_cnt = 0;
        }
    }
    else
    {
        shoot_control.time_cnt = 0;
    }

    if (shoot_control.continue_flag == 1)
        shoot_control.shoot_mode = SHOOT_CONTINUE;

    if ((shoot_control.last_fire_trigger && !shoot_control.fire_trigger) ||
        (!shoot_control.fire_left && shoot_control.last_fire_left))
    {
        shoot_control.shoot_mode = SHOOT_READY_FRIC;
        shoot_control.continue_flag = 0;
    }

    if (input->auto_aim_enabled)
    {
        if (self_aim_mode == 2)
        {
            if (shoot_control.fire_trigger || (shoot_control.fire_left && shoot_control.last_fire_left))
                shoot_control.shoot_mode = SHOOT_SINGLE;
        }
        else
        {
            shoot_control.continue_flag = 0;
            shoot_control.shoot_mode = SHOOT_STOP;
        }
    }
}

static void shoot_update_friction(void)
{
    if (!shoot_control.fric_flag)
    {
        shoot_control.friction_left_speed_set = 0.0f;
        shoot_control.friction_right_speed_set = 0.0f;
        shoot_control.friction_speed_set_state = 0;
        return;
    }

    if (shoot_control.friction_speed_set_state == 0)
    {
        shoot_control.friction_left_speed_set -= 50;
        shoot_control.friction_right_speed_set += 50;
        if (shoot_control.friction_left_speed_set <= -5900 &&
            shoot_control.friction_right_speed_set >= 5900)
            shoot_control.friction_speed_set_state = 1;
        return;
    }

    if (shoot_control.friction_speed_down && !shoot_control.last_friction_speed_down)
    {
        shoot_control.friction_right_speed_set -= 100;
        shoot_control.friction_left_speed_set += 100;
    }
    if (shoot_control.friction_speed_up && !shoot_control.last_friction_speed_up)
    {
        shoot_control.friction_right_speed_set += 100;
        shoot_control.friction_left_speed_set -= 100;
    }
    shoot_control.friction_right_speed_set =
        fp32_constrain(shoot_control.friction_right_speed_set, -6500, 6500);
    shoot_control.friction_left_speed_set =
        fp32_constrain(shoot_control.friction_left_speed_set, -6500, 6500);
}

void shoot_init(void)
{
    shoot_control = (shoot_control_t){0};
    PID_init(&shoot_control.friction_left_motor_speed_pid, PID_POSITION, friction_speed_pid,
             FRICTION_SPEED_PID_MAX_OUT, FRICTION_SPEED_PID_MAX_IOUT);
    PID_init(&shoot_control.friction_right_motor_speed_pid, PID_POSITION, friction_speed_pid,
             FRICTION_SPEED_PID_MAX_OUT, FRICTION_SPEED_PID_MAX_IOUT);
    PID_init(&shoot_control.friction_left_motor_current_pid, PID_POSITION, friction_current_pid,
             FRICTION_CURRENT_PID_MAX_OUT, FRICTION_CURRENT_PID_MAX_IOUT);
    PID_init(&shoot_control.friction_right_motor_current_pid, PID_POSITION, friction_current_pid,
             FRICTION_CURRENT_PID_MAX_OUT, FRICTION_CURRENT_PID_MAX_IOUT);
    shoot_control.shoot_mode = SHOOT_STOP;
    shoot_control.friction_motor_measure[0] = get_chassis_motor_measure_point(0);
    shoot_control.friction_motor_measure[1] = get_chassis_motor_measure_point(1);
}

const shoot_control_t *shoot_step(const gimbal_operator_input_t *input, uint8_t self_aim_mode)
{
    if (input == NULL)
        return &shoot_control;

    shoot_update_input(input);
    shoot_filter_speed();
    shoot_update_mode(input, self_aim_mode);
    shoot_update_friction();

    PID_calc(&shoot_control.friction_left_motor_speed_pid, shoot_control.friction_left_speed,
             shoot_control.friction_left_speed_set);
    PID_calc(&shoot_control.friction_right_motor_speed_pid, shoot_control.friction_right_speed,
             shoot_control.friction_right_speed_set);
    PID_calc(&shoot_control.friction_left_motor_current_pid,
             shoot_control.friction_motor_measure[0]->given_current,
             shoot_control.friction_left_motor_speed_pid.out);
    PID_calc(&shoot_control.friction_right_motor_current_pid,
             shoot_control.friction_motor_measure[1]->given_current,
             shoot_control.friction_right_motor_speed_pid.out);
    shoot_control.shoot_left_given_current = shoot_control.friction_left_motor_current_pid.out;
    shoot_control.shoot_right_given_current = shoot_control.friction_right_motor_current_pid.out;
    return &shoot_control;
}
