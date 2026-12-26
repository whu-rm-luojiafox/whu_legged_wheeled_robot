#include "gimbal_command.h"
#include "gimbal_config.h"
#include "chassis_height.h"
#include <stddef.h>

static inline float gimbal_command_constrain(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static inline int16_t gimbal_command_deadband(int16_t channel, int16_t deadband)
{
    return channel > deadband || channel < -deadband ? channel : 0;
}

static void gimbal_command_apply_remote_motion(const gimbal_operator_input_t *input,
                                               chassis_data_t *command)
{
#if GIMBAL_RC_INPUT_ENABLED
    switch (input->mode_switch)
    {
    case 0:
        command->chassis_mode = CHASSIS_MODE_OFF;
        break;
    case 1:
        command->chassis_mode = input->command_enabled ? CHASSIS_MOVE_ON : CHASSIS_MODE_OFF;
        break;
    case 2:
        command->chassis_mode = CHASSIS_MODE_DEBUG;
        break;
    default:
        break;
    }

    const int16_t vx_channel =
        gimbal_command_deadband(input->vx_channel, CHASSIS_RC_DEADLINE);
    const int16_t vy_channel =
        gimbal_command_deadband(input->vy_channel, CHASSIS_RC_DEADLINE);
    command->vx_set = gimbal_command_constrain(vx_channel * CHASSIS_VX_RC_SEN, -2.0f, 3.0f);
    command->vy_set = gimbal_command_constrain(vy_channel * -CHASSIS_VY_RC_SEN, -2.0f, 3.0f);
    command->wz_set = -CHASSIS_WZ_RC_SEN * input->wz_channel;
#else
    (void)input;
    (void)command;
#endif
}

#if GIMBAL_KEY_INPUT_ENABLED
static void gimbal_command_apply_keyboard_motion(const gimbal_operator_input_t *input,
                                                  chassis_data_t *command)
{
    /* 基础移动顺序沿用 W、S、A、D、Q、E。Shift 再按轴覆盖。 */
    if (input->key_forward)
        command->vx_set = 2.0f;
    else if (input->key_backward)
        command->vx_set = -2.0f;
    else if (input->key_left)
        command->vy_set = 2.0f;
    else if (input->key_right)
        command->vy_set = -2.0f;
    else if (input->key_turn_left)
        command->wz_set = 8.0f;
    else if (input->key_turn_right)
        command->wz_set = -8.0f;

    if (!input->key_boost)
        return;
    if (input->key_forward)
        command->vx_set = 2.2f;
    else if (input->key_backward)
        command->vx_set = -2.2f;
    if (input->key_left)
        command->vy_set = 2.2f;
    else if (input->key_right)
        command->vy_set = -2.2f;
}

static void gimbal_command_apply_keyboard_height(const gimbal_operator_input_t *input,
                                                  chassis_data_t *command)
{
    if (input->key_height_reset)
        command->high_set = CHASSIS_DRIVE_RESET_M;
    if (input->key_height_up)
        command->high_set += 0.00015f;
    else if (input->key_height_down)
        command->high_set -= 0.00015f;
    command->high_set = gimbal_command_constrain(command->high_set, CHASSIS_DRIVE_MIN_M,
                                                  CHASSIS_DRIVE_MAX_M);
}
#endif

static void gimbal_command_apply_action_input(const gimbal_operator_input_t *input,
                                               const gimbal_shoot_snapshot_t *shoot,
                                               chassis_data_t *command)
{
#if GIMBAL_KEY_INPUT_ENABLED
    gimbal_command_apply_keyboard_motion(input, command);
    command->jump_flag = input->key_jump;
    command->climb_flag = input->key_climb && command->chassis_mode == CHASSIS_MOVE_ON;
    gimbal_command_apply_keyboard_height(input, command);
    command->ui_init_flag = input->key_ui_init;
    command->recovery_flag = (input->key_recovery || input->left_switch == 1u) &&
                             command->chassis_mode == CHASSIS_MOVE_ON;
#else
    (void)input;
    command->climb_flag = 0u;
    command->recovery_flag = 0u;
#endif
    if (shoot != NULL)
    {
        command->shoot_mode_rc = shoot->mode;
        switch (shoot->mode)
        {
        case SHOOT_READY_FRIC:
        case SHOOT_SINGLE:
        case SHOOT_CONTINUE:
            command->fric_flag = 1u;
            break;
        default:
            command->fric_flag = 0u;
            break;
        }
        command->fric_speed_set = shoot->friction_speed_set;
    }
    else
    {
        command->shoot_mode_rc = SHOOT_STOP;
        command->fric_flag = 0u;
        command->fric_speed_set = 0.0f;
    }
}

static void gimbal_command_update_yaw_reference(const gimbal_operator_input_t *input,
                                                 const gimbal_command_feedback_t *feedback,
                                                 chassis_data_t *command)
{
    int16_t yaw_channel = 0;
    if (command->chassis_mode == CHASSIS_MODE_OFF)
    {
        command->yaw_angle_set = command->yaw_angle;
        command->high_set = CHASSIS_DRIVE_RESET_M;
    }
    if (command->chassis_mode == CHASSIS_MODE_DEBUG)
        command->high_set = CHASSIS_DRIVE_RESET_M;
#if GIMBAL_RC_INPUT_ENABLED
    yaw_channel = gimbal_command_deadband(input->yaw_channel, RC_DEADBAND);
#endif

    if (command->chassis_mode == CHASSIS_MODE_OFF)
        return;
    if (!input->auto_aim_enabled)
    {
        command->yaw_angle_set -= yaw_channel * YAW_RC_SEN + input->mouse_x * YAW_MOUSE_SEN;
        return;
    }
    if (feedback->self_aim_yaw_angle_deg == 0.0f || feedback->self_aim_mode == 0u)
    {
        command->yaw_angle_set -= yaw_channel * YAW_RC_SEN + input->mouse_x * YAW_MOUSE_SEN;
        return;
    }

    float new_yaw_angle = feedback->self_aim_yaw_angle_deg;
    float angle_diff = new_yaw_angle - command->yaw_angle_set;
    /* 走当前偏航角附近的等价目标，避免跨 ±180° 时跳变。 */
    while (angle_diff > 180.0f)
        angle_diff -= 360.0f;
    while (angle_diff < -180.0f)
        angle_diff += 360.0f;
    command->yaw_angle_set += angle_diff;
}

void gimbal_command_init(chassis_data_t *command)
{
    if (command != NULL)
        command->high_set = CHASSIS_DRIVE_RESET_M;
}

void gimbal_command_update(const gimbal_operator_input_t *input,
                           const gimbal_command_feedback_t *feedback,
                           const gimbal_shoot_snapshot_t *shoot,
                           chassis_data_t *command)
{
    if (input == NULL || feedback == NULL || command == NULL)
        return;

    gimbal_command_apply_remote_motion(input, command);
    gimbal_command_apply_action_input(input, shoot, command);
    gimbal_command_update_yaw_reference(input, feedback, command);

    command->auto_flag = input->auto_aim_enabled ? 1u : 0u;
    command->yaw_angle = feedback->yaw_angle_deg;
    command->yaw_gyro = feedback->yaw_gyro_rad_s;
    command->pitch_angle = feedback->pitch_angle_deg;
}
