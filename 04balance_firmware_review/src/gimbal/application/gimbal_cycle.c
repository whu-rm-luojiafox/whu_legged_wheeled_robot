#include "gimbal_cycle.h"
#include "gimbal_task.h"
#include "gimbal_config.h"
#include "gimbal_command.h"
#include "gimbal_link_tx.h"
#include "gimbal_motion_runtime.h"
#include "gimbal_remote_motion.h"
#include "arm_math.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "ins_task.h"
#include "pid.h"
#include "self_aim.h"
#include "shoot.h"
#include "user_lib.h"
#include <math.h>
#include <string.h>

#define rc_deadband_limit(input, output, dealine)                                                            \
    {                                                                                                        \
        if ((input) > (dealine) || (input) < -(dealine))                                                     \
        {                                                                                                    \
            (output) = (input);                                                                              \
        }                                                                                                    \
        else                                                                                                 \
        {                                                                                                    \
            (output) = 0;                                                                                    \
        }                                                                                                    \
    }

/* 保留调试符号。写权限只在本周期模块内，外部只能取得只读状态快照。 */
gimbal_control_t gimbal_control;
chassis_data_t chassis_data;
static gimbal_public_state_t gimbal_state;

static void gimbal_update_mode(gimbal_control_t *control);
static void gimbal_update_operator_input(gimbal_control_t *control);
static void gimbal_update_feedback(gimbal_control_t *control);
static void gimbal_update_pitch_reference(gimbal_control_t *control);
static void gimbal_calculate_pitch_current(gimbal_control_t *control);

static const fp32 pitch_angle_pid_gains[3] = {PITCH_ANGLE_PID_KP, PITCH_ANGLE_PID_KI, PITCH_ANGLE_PID_KD};
static const fp32 pitch_gyro_pid_gains[3] = {PITCH_GYRO_PID_KP, PITCH_GYRO_PID_KI, PITCH_ANGLE_PID_KD};

static void gimbal_publish_state(void)
{
    taskENTER_CRITICAL();
    gimbal_state.yaw_angle_deg = gimbal_control.gimbal_yaw_motor.absolute_angle;
    gimbal_state.pitch_angle_deg = gimbal_control.gimbal_pitch_motor.absolute_angle;
    gimbal_state.pitch_mode = gimbal_control.gimbal_pitch_motor.gimbal_motor_mode;
    gimbal_state.auto_aim_enabled = gimbal_control.run.auto_aim_enabled;
    ++gimbal_state.sequence;
    taskEXIT_CRITICAL();
}

void gimbal_state_snapshot(gimbal_public_state_t *state)
{
    if (state == 0)
        return;

    taskENTER_CRITICAL();
    *state = gimbal_state;
    taskEXIT_CRITICAL();
}

void gimbal_cycle_init(void)
{
    memset(&gimbal_control, 0, sizeof gimbal_control);
    memset(&chassis_data, 0, sizeof chassis_data);
    taskENTER_CRITICAL();
    gimbal_state = (gimbal_public_state_t){0};
    taskEXIT_CRITICAL();

    gimbal_control.INS = ins_get_state();
    gimbal_control.gimbal_INT_angle_point = ins_get_angles();
    gimbal_control.gimbal_INT_gyro_point = get_gyro_data_point();
    gimbal_control.self_aim_input = get_selfaim_data();
    remote_input_read(&gimbal_control.remote);

    gimbal_mode_state_reset(&gimbal_control.run.mode);
    gimbal_command_reset(&gimbal_control);

    gimbal_control.gimbal_pitch_motor.gimbal_motor_mode =
        gimbal_control.gimbal_yaw_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_OFF;
    chassis_data.shoot_mode_rc = SHOOT_STOP;
    chassis_data.chassis_mode = CHASSIS_MODE_OFF;
    gimbal_control.gimbal_pitch_motor.absolute_angle_set =
        gimbal_control.gimbal_pitch_motor.absolute_angle;
    gimbal_control.gimbal_pitch_motor.motor_gyro_set =
        gimbal_control.gimbal_pitch_motor.motor_gyro;
    chassis_data.yaw_angle_set = gimbal_control.gimbal_yaw_motor.absolute_angle;

    PID_init(&gimbal_control.gimbal_pitch_motor.gimbal_motor_angle_pid, PID_POSITION,
             pitch_angle_pid_gains, PITCH_ANGLE_PID_MAX_OUT, PITCH_ANGLE_PID_MAX_IOUT);
    PID_init(&gimbal_control.gimbal_pitch_motor.gimbal_motor_gyro_pid, PID_POSITION,
             pitch_gyro_pid_gains, PITCH_GYRO_PID_MAX_OUT, PITCH_GYRO_PID_MAX_IOUT);
    gimbal_update_feedback(&gimbal_control);

    gimbal_command_init(&chassis_data);
    gimbal_motion_runtime_init();
    shoot_Init();
    gimbal_link_tx_init();
    gimbal_publish_state();
}

static void gimbal_update_mode(gimbal_control_t *control)
{
    gimbal_motor_t *pitch = &control->gimbal_pitch_motor;
    const gimbal_motor_mode_e next = gimbal_mode_update(
        &control->run.mode, pitch->gimbal_motor_mode, pitch->last_gimbal_motor_mode,
        pitch->absolute_angle, control->remote.rc.s[GIMBAL_MODE_CHANNEL],
        control->remote.rc.s[GIMBAL_RC_PAUSE_BUTTON], control->run.command_enabled,
        (uint8_t)(toe_is_error(DBUS_TOE) || !control->remote.online || !control->remote.valid));
    pitch->gimbal_motor_mode = next;
    pitch->last_gimbal_motor_mode = next;
}

static void gimbal_update_operator_input(gimbal_control_t *control)
{
    control->last_press_l = control->press_l;
    control->press_l = control->remote.mouse.press_l;
    control->last_press_r = control->press_r;
    control->press_r = control->remote.mouse.press_r;
    control->lastkeyboard = control->keyboard;
    control->keyboard = control->remote.key.v;
    control->aim_last_press = control->aim_press;
    control->aim_press = control->remote.rc.s[GIMBAL_RC_PAUSE_BUTTON];
}

static void gimbal_update_feedback(gimbal_control_t *control)
{
    control->gimbal_pitch_motor.relative_angle = 0;
    control->gimbal_pitch_motor.absolute_angle =
        *(control->gimbal_INT_angle_point + INS_PITCH_ADDRESS_OFFSET);
    control->gimbal_pitch_motor.motor_gyro =
        *(control->gimbal_INT_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET);
    /* 偏航编码器由底盘板采集，本板只发布 IMU 的累计偏航。 */
    control->gimbal_yaw_motor.absolute_angle = INS.YawTotalAngle;
    control->gimbal_yaw_motor.motor_gyro =
        arm_cos_f32(control->gimbal_pitch_motor.relative_angle) *
            (*(control->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET)) -
        arm_sin_f32(control->gimbal_pitch_motor.relative_angle) *
            (*(control->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET));

    gimbal_update_operator_input(control);

    control->gimbal_pitch_motor.last_self_aim_pitch_angle =
        control->gimbal_pitch_motor.self_aim_pitch_angle;
    control->gimbal_yaw_motor.last_self_aim_yaw_angle =
        control->gimbal_yaw_motor.self_aim_yaw_angle;
    if (control->self_aim_input != 0)
    {
        control->gimbal_pitch_motor.self_aim_pitch_angle =
            control->self_aim_input->pitch / PI * 180.0f;
        control->gimbal_yaw_motor.self_aim_yaw_angle =
            control->self_aim_input->yaw / PI * 180.0f;
    }
    else
    {
        control->gimbal_pitch_motor.self_aim_pitch_angle = 0.0f;
        control->gimbal_yaw_motor.self_aim_yaw_angle = 0.0f;
    }
}

static void gimbal_update_pitch_reference(gimbal_control_t *control)
{
    gimbal_motor_t *pitch = &control->gimbal_pitch_motor;
    int16_t pitch_channel = 0;
#if GIMBAL_RC_INPUT_ENABLED
    rc_deadband_limit(control->remote.rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);
#endif

    if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO && control->run.auto_aim_enabled)
    {
        if (pitch->self_aim_pitch_angle == 0)
        {
            pitch->absolute_angle_set +=
                pitch_channel * PITCH_RC_SEN + control->remote.mouse.y * PITCH_MOUSE_SEN;
        }
        else
        {
            pitch->absolute_angle_set = pitch->self_aim_pitch_angle;
        }
        if (pitch->absolute_angle_set < -26)
            pitch->absolute_angle_set = -26;
        else if (pitch->absolute_angle_set > 15)
            pitch->absolute_angle_set = 15;
    }
    else if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO && !control->run.auto_aim_enabled)
    {
        pitch->absolute_angle_set +=
            pitch_channel * PITCH_RC_SEN + control->remote.mouse.y * PITCH_MOUSE_SEN;
        if (pitch->absolute_angle_set < -26)
            pitch->absolute_angle_set = -26;
        else if (pitch->absolute_angle_set > 15)
            pitch->absolute_angle_set = 15;
    }
    else if (pitch->gimbal_motor_mode == GIMBAL_INIT)
    {
        pitch->absolute_angle_set = INIT_PITCH_SET;
    }
}

static void gimbal_calculate_pitch_current(gimbal_control_t *control)
{
    gimbal_motor_t *pitch = &control->gimbal_pitch_motor;
    if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_OFF)
    {
        pitch->given_current = 0;
        PID_clear(&pitch->gimbal_motor_angle_pid);
        PID_clear(&pitch->gimbal_motor_gyro_pid);
    }
    else if (pitch->absolute_angle > 90.0f || pitch->absolute_angle < -90.0f)
    {
        pitch->given_current = 0;
        PID_clear(&pitch->gimbal_motor_angle_pid);
        PID_clear(&pitch->gimbal_motor_gyro_pid);
    }
    else if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO ||
             pitch->gimbal_motor_mode == GIMBAL_INIT)
    {
        PID_calc(&pitch->gimbal_motor_angle_pid, pitch->absolute_angle,
                 pitch->absolute_angle_set);
        PID_calc(&pitch->gimbal_motor_gyro_pid, pitch->motor_gyro,
                 pitch->gimbal_motor_angle_pid.out);
        pitch->given_current = (int16_t)(pitch->gimbal_motor_gyro_pid.out);
    }
}

void gimbal_cycle_step(const remote_input_t *remote)
{
    if (remote != 0)
        gimbal_control.remote = *remote;

    gimbal_control.shoot = shoot_control_loop(&gimbal_control.remote,
                                             gimbal_control.run.auto_aim_enabled);
    const gimbal_motion_input_t source = gimbal_remote_motion_sample();
    gimbal_command_update(&gimbal_control, &chassis_data);
    gimbal_motion_runtime_publish(&chassis_data, source);
    gimbal_update_mode(&gimbal_control);
    gimbal_update_feedback(&gimbal_control);
    gimbal_update_pitch_reference(&gimbal_control);
    gimbal_calculate_pitch_current(&gimbal_control);
    gimbal_control.shoot = shoot_control_loop(&gimbal_control.remote,
                                             gimbal_control.run.auto_aim_enabled);

    CAN_cmd_gimbal(0, -gimbal_control.gimbal_pitch_motor.given_current, 0, 0);
    CAN_cmd_chassis(gimbal_control.shoot->shoot_left_given_current,
                    gimbal_control.shoot->shoot_right_given_current, 0, 0);
    gimbal_link_tx_publish(&chassis_data);
    gimbal_publish_state();
}
