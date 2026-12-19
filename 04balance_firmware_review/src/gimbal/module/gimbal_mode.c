#include "gimbal_mode.h"
#include "gimbal_config.h"
#include "remote_control.h"
#include <math.h>

void gimbal_mode_state_reset(gimbal_mode_state_t *state)
{
    if (state != 0)
        *state = (gimbal_mode_state_t){0};
}

gimbal_motor_mode_e gimbal_mode_update(gimbal_mode_state_t *state, gimbal_motor_mode_e current,
                                       gimbal_motor_mode_e last, fp32 absolute_angle_deg,
                                       uint8_t mode_switch, uint8_t pause_switch,
                                       uint8_t command_enabled, uint8_t remote_error)
{
    if (state == 0)
        return current;

    if (current == GIMBAL_INIT)
    {
        if (fabsf(absolute_angle_deg - INIT_PITCH_SET) < GIMBAL_INIT_ANGLE_ERROR)
        {
            if (state->init_stop_time < GIMBAL_INIT_STOP_TIME)
                ++state->init_stop_time;
        }
        else if (state->init_time < GIMBAL_INIT_TIME)
        {
            ++state->init_time;
        }

        /* 超过最长初始化时间、稳定到中值，或退出条件出现后进入下一状态。 */
        if (state->init_time < GIMBAL_INIT_TIME && state->init_stop_time < GIMBAL_INIT_STOP_TIME &&
            !switch_is_down(mode_switch) && !remote_error)
            return current;

        state->init_time = 0;
        state->init_stop_time = 0;
    }

    if (mode_switch == 0 || remote_error)
        current = GIMBAL_MOTOR_OFF;
    else if (mode_switch == 1 || pause_switch == 2)
        current = command_enabled ? GIMBAL_MOTOR_GYRO : GIMBAL_MOTOR_OFF;

    if (last == GIMBAL_MOTOR_OFF && current != GIMBAL_MOTOR_OFF)
        current = GIMBAL_INIT;

    return current;
}
