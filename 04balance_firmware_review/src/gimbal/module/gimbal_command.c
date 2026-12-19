#include "gimbal_command.h"
#include "gimbal_config.h"
#include "gimbal_task.h"
#include "self_aim.h"
#include "user_lib.h"
#include <stddef.h>

#if GIMBAL_RC_INPUT_ENABLED
static void gimbal_apply_remote_motion(const remote_input_t *remote, gimbal_control_t *control,
                                       chassis_data_t *command);
#endif
static void gimbal_apply_keyboard(gimbal_control_t *control, chassis_data_t *command);
static void gimbal_update_yaw_reference(const gimbal_control_t *control, chassis_data_t *command);

static inline int16_t gimbal_channel_deadband(int16_t channel, int16_t deadband)
{
    return channel > deadband || channel < -deadband ? channel : 0;
}

void gimbal_command_init(chassis_data_t *command)
{
    command->high_set = 0.19f;
}

void gimbal_command_reset(gimbal_control_t *control)
{
    if (control == NULL)
        return;
    control->run.auto_aim_enabled = 0u;
    control->run.command_enabled = 1u;
}

void gimbal_command_update(gimbal_control_t *control, chassis_data_t *command)
{
    if (control == NULL)
    {
        return;
    }

    /* 键盘覆盖摇杆给出的运动参考，随后更新偏航与板间反馈。 */
#if GIMBAL_RC_INPUT_ENABLED
    gimbal_apply_remote_motion(&control->remote, control, command);
#endif
    gimbal_apply_keyboard(control, command);
    gimbal_update_yaw_reference(control, command);

    command->auto_flag = control->run.auto_aim_enabled ? 1u : 0u;
    command->yaw_angle = control->gimbal_yaw_motor.absolute_angle;
    command->yaw_gyro = control->gimbal_yaw_motor.motor_gyro;
    command->pitch_angle = control->gimbal_pitch_motor.absolute_angle;
}

#if GIMBAL_RC_INPUT_ENABLED
static void gimbal_apply_remote_motion(const remote_input_t *remote, gimbal_control_t *control,
                                       chassis_data_t *command)
{
    switch (remote->rc.s[GIMBAL_MODE_CHANNEL])
    {
    case 0:
        command->chassis_mode = CHASSIS_MODE_OFF;
        break;
    case 1:
        command->chassis_mode = control->run.command_enabled ? CHASSIS_MODE_ON : CHASSIS_MODE_OFF;
        break;
    case 2:
        command->chassis_mode = CHASSIS_MODE_DEBUG;
        break;
    default:
        break;
    }

    const int16_t vx_channel = gimbal_channel_deadband(remote->rc.ch[CHASSIS_X_CHANNEL], CHASSIS_RC_DEADLINE);
    const int16_t vy_channel = gimbal_channel_deadband(remote->rc.ch[CHASSIS_Y_CHANNEL], CHASSIS_RC_DEADLINE);
    command->vx_set = fp32_constrain(vx_channel * CHASSIS_VX_RC_SEN, -2.0f, 3.0f);
    command->vy_set = fp32_constrain(vy_channel * -CHASSIS_VY_RC_SEN, -2.0f, 3.0f);
    command->wz_set = -CHASSIS_WZ_RC_SEN * remote->rc.ch[CHASSIS_WZ_CHANNEL];
}
#endif

#if GIMBAL_KEY_INPUT_ENABLED
static void gimbal_apply_keyboard_motion(uint16_t keys, chassis_data_t *command)
{
    /* 基础移动顺序沿用 W、S、A、D、Q、E。Shift 再按轴覆盖。 */
    if (keys & KEY_PRESSED_OFFSET_W)
    {
        command->vx_set = 2.0f;
    }
    else if (keys & KEY_PRESSED_OFFSET_S)
    {
        command->vx_set = -2.0f;
    }
    else if (keys & KEY_PRESSED_OFFSET_A)
    {
        command->vy_set = 2.0f;
    }
    else if (keys & KEY_PRESSED_OFFSET_D)
    {
        command->vy_set = -2.0f;
    }
    else if (keys & KEY_PRESSED_OFFSET_Q)
    {
        command->wz_set = 8.0f;
    }
    else if (keys & KEY_PRESSED_OFFSET_E)
    {
        command->wz_set = -8.0f;
    }

    if (!(keys & KEY_PRESSED_OFFSET_SHIFT))
    {
        return;
    }
    if (keys & KEY_PRESSED_OFFSET_W)
    {
        command->vx_set = 2.2f;
    }
    else if (keys & KEY_PRESSED_OFFSET_S)
    {
        command->vx_set = -2.2f;
    }
    if (keys & KEY_PRESSED_OFFSET_A)
    {
        command->vy_set = 2.2f;
    }
    else if (keys & KEY_PRESSED_OFFSET_D)
    {
        command->vy_set = -2.2f;
    }
}

static void gimbal_apply_keyboard_height(uint16_t keys, chassis_data_t *command)
{
    if (keys & KEY_PRESSED_OFFSET_Z)
    {
        command->high_set = 0.15f;
    }

    if (keys & KEY_PRESSED_OFFSET_X)
    {
        command->high_set += 0.00015f;
    }
    else if (keys & KEY_PRESSED_OFFSET_C)
    {
        command->high_set -= 0.00015f;
    }
}
#endif

static void gimbal_apply_keyboard(gimbal_control_t *control, chassis_data_t *command)
{
#if GIMBAL_KEY_INPUT_ENABLED
    const uint16_t keys = control->keyboard;
    gimbal_apply_keyboard_motion(keys, command);

    /* Ctrl 只在按下沿切换。拨杆模式在本拍已经计算，下一拍应用。 */
    if ((keys & KEY_PRESSED_OFFSET_CTRL) && !(control->lastkeyboard & KEY_PRESSED_OFFSET_CTRL))
    {
        control->run.command_enabled = !control->run.command_enabled;
    }

    command->jump_flag = (keys & KEY_PRESSED_OFFSET_G) != 0u;
    /* F 和 R 的动作按下沿由底盘识别。 */
    command->climb_flag = (keys & KEY_PRESSED_OFFSET_F) != 0u && command->chassis_mode == CHASSIS_MODE_ON;
    gimbal_apply_keyboard_height(keys, command);

    if ((control->aim_press == 1 && control->aim_last_press == 0) ||
        (control->press_r == 1 && control->last_press_r == 0) ||
        (control->press_r == 0 && control->last_press_r == 1))
    {
        control->run.auto_aim_enabled = !control->run.auto_aim_enabled;
    }

    const shoot_control_t *shoot = control->shoot;
    if (shoot != NULL)
    {
        command->shoot_mode_rc = shoot->shoot_mode;
        switch (shoot->shoot_mode)
        {
        case 1:
        case 3:
        case 4:
            command->fric_flag = 1;
            break;
        default:
            command->fric_flag = 0;
            break;
        }
        command->fric_speed_set = shoot->friction_right_speed_set;
    }
    else
    {
        command->shoot_mode_rc = SHOOT_STOP;
        command->fric_flag = 0;
        command->fric_speed_set = 0.0f;
    }
    command->ui_init_flag = (keys & KEY_PRESSED_OFFSET_V) != 0u;
    command->recovery_flag = ((keys & KEY_PRESSED_OFFSET_R) != 0u ||
                              control->remote.rc.s[GIMBAL_RC_LEFT_BUTTON] == 1) &&
                             command->chassis_mode == CHASSIS_MODE_ON;
#else
    command->climb_flag = 0u;
    command->recovery_flag = 0u;
#endif
}

static void gimbal_update_yaw_reference(const gimbal_control_t *control, chassis_data_t *command)
{
    int16_t yaw_channel = 0;
    if (command->chassis_mode == CHASSIS_MODE_OFF)
    {
        command->yaw_angle_set = command->yaw_angle;
        command->high_set = 0.19f;
    }
    if (command->chassis_mode == CHASSIS_MODE_DEBUG)
    {
        command->high_set = 0.19f;
    }
#if GIMBAL_RC_INPUT_ENABLED
    yaw_channel = gimbal_channel_deadband(control->remote.rc.ch[YAW_CHANNEL], RC_DEADBAND);
#endif
    if ((command->chassis_mode != CHASSIS_MODE_OFF) && !control->run.auto_aim_enabled)
    {
        command->yaw_angle_set -= yaw_channel * YAW_RC_SEN + control->remote.mouse.x * YAW_MOUSE_SEN;
    }
    else if ((command->chassis_mode != CHASSIS_MODE_OFF) && control->run.auto_aim_enabled)
    {
        float new_yaw_angle;
        const uint8_t aim_mode = control->self_aim_input != NULL ? control->self_aim_input->mode : 0u;
        if (control->gimbal_yaw_motor.self_aim_yaw_angle == 0 || aim_mode == 0)
        {
            command->yaw_angle_set -=
                yaw_channel * YAW_RC_SEN + control->remote.mouse.x * YAW_MOUSE_SEN;
        }
        else
        {
            new_yaw_angle = control->gimbal_yaw_motor.self_aim_yaw_angle;
            float angle_diff = new_yaw_angle - command->yaw_angle_set;

            /* 走当前偏航角附近的等价目标，避免跨 ±180° 时跳变。 */
            while (angle_diff > 180.0f)
            {
                angle_diff -= 360.0f;
            }
            while (angle_diff < -180.0f)
            {
                angle_diff += 360.0f;
            }
            new_yaw_angle = command->yaw_angle_set + angle_diff;
            command->yaw_angle_set = new_yaw_angle;
        }
    }
}
