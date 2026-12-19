/**
  ****************************(C) WHU_BALANCE_GIMBAL****************************
  * @file    gimbal_task.c
  * @brief   gimbal control task, because use the euler angle calculated by
  *          gyro sensor, range (-pi,pi), angle set-point must be in this
  *          range.gimbal has two control mode, gyro mode and enconde mode
  *          gyro mode: use euler angle to control, encond mode: use enconde
  *          angle to control. and has some special mode:cali mode, motionless
  *          mode.
  *
  *          完成云台控制任务，由于云台使用陀螺仪解算出的角度，其范围在（-pi,pi）
  *          故而设置目标角度均为范围，存在许多对角度计算的函数。云台主要分为2种
  *          状态，陀螺仪控制状态是利用板载陀螺仪解算的姿态角进行控制，编码器控制
  *          状态是通过电机反馈的编码值控制的校准，此外还有校准状态，停止状态等。
  *
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *  V2.0.0     Nov-16-2025     xzicr           增加控制模块
  ****************************(C)WHU_BALANCE_GIMBAL****************************
  */

#include "gimbal_task.h"
#include "gimbal_config.h"
#include "main.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "can_receive.h"
#include "user_lib.h"
#include "detect_task.h"
#include "remote_control.h"
#include "ins_task.h"
#include "pid.h"
#include "self_aim.h"
#include "stm32f4xx_hal.h"
#include "usart.h"
#include "uart_task.h"
#include "gimbal_command.h"

/* 宏定义 */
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

/* 保留波形和板间数据的全局符号。 */
gimbal_control_t gimbal_control;

static const fp32 pitch_angle_pid_gains[3] = {PITCH_ANGLE_PID_KP, PITCH_ANGLE_PID_KI, PITCH_ANGLE_PID_KD};
static const fp32 pitch_gyro_pid_gains[3] = {PITCH_GYRO_PID_KP, PITCH_GYRO_PID_KI, PITCH_ANGLE_PID_KD};

chassis_data_t chassis_data;
InputData *Self_aim_data;

static void gimbal_init(gimbal_control_t *control);
static void gimbal_update_mode(gimbal_control_t *control);
static void gimbal_update_feedback(gimbal_control_t *control);
static void gimbal_update_pitch_reference(gimbal_control_t *control);
static void gimbal_calculate_pitch_current(gimbal_control_t *control);

/* 每拍先生成底盘指令，再刷新反馈和计算俯仰输出。 */
void gimbal_task(void const *pvParameters)
{
    vTaskDelay(GIMBAL_TASK_INIT_TIME);

    gimbal_init(&gimbal_control);
    gimbal_command_init(&chassis_data);
    shoot_Init();

    while (1)
    {
        /* 保留原有两次调用及各自所在的阶段。 */
        gimbal_control.shoot = shoot_control_loop();
        gimbal_command_update(&gimbal_control, &chassis_data);
        gimbal_update_mode(&gimbal_control);
        gimbal_update_feedback(&gimbal_control);
        gimbal_update_pitch_reference(&gimbal_control);
        gimbal_calculate_pitch_current(&gimbal_control);
        gimbal_control.shoot = shoot_control_loop();

        CAN_cmd_gimbal(0, -gimbal_control.gimbal_pitch_motor.given_current, 0, 0);

        CAN_cmd_chassis(gimbal_control.shoot->shoot_left_given_current,
                        gimbal_control.shoot->shoot_right_given_current, 0, 0);
        vTaskDelay(GIMBAL_CONTROL_TIME);
    }
}

static void gimbal_init(gimbal_control_t *control)
{
    // 初始化陀螺仪 遥控器  自瞄数据
    control->INS = ins_get_state();
    control->gimbal_INT_angle_point = ins_get_angles();
    control->gimbal_INT_gyro_point = get_gyro_data_point();
    control->gimbal_rc_ctrl = get_remote_control_point();
    Self_aim_data = get_selfaim_data();

    // 模式初始化
    control->gimbal_pitch_motor.gimbal_motor_mode = control->gimbal_yaw_motor.last_gimbal_motor_mode =
        GIMBAL_MOTOR_OFF;
    chassis_data.shoot_mode_rc = 0;
    chassis_data.chassis_mode = 0;
    control->gimbal_pitch_motor.absolute_angle_set = control->gimbal_pitch_motor.absolute_angle;
    control->gimbal_pitch_motor.motor_gyro_set = control->gimbal_pitch_motor.motor_gyro;
    chassis_data.yaw_angle_set = control->gimbal_yaw_motor.absolute_angle;

    // PID初始化
    PID_init(&control->gimbal_pitch_motor.gimbal_motor_angle_pid, PID_POSITION, pitch_angle_pid_gains,
             PITCH_ANGLE_PID_MAX_OUT, PITCH_ANGLE_PID_MAX_IOUT);
    PID_init(&control->gimbal_pitch_motor.gimbal_motor_gyro_pid, PID_POSITION, pitch_gyro_pid_gains,
             PITCH_GYRO_PID_MAX_OUT, PITCH_GYRO_PID_MAX_IOUT);
    gimbal_update_feedback(control);
}

static void gimbal_update_mode(gimbal_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    gimbal_motor_t *pitch = &control->gimbal_pitch_motor;
    if (pitch->gimbal_motor_mode == GIMBAL_INIT)
    {
        static uint16_t init_time = 0;
        static uint16_t init_stop_time = 0;
        if (fabs(pitch->absolute_angle - INIT_PITCH_SET) < GIMBAL_INIT_ANGLE_ERROR)
        {
            if (init_stop_time < GIMBAL_INIT_STOP_TIME)
            {
                init_stop_time++;
            }
        }
        else
        {
            if (init_time < GIMBAL_INIT_TIME)
            {
                init_time++;
            }
        }

        // 超过初始化最大时间，或者已经稳定到中值一段时间，退出初始化状态开关打下档，或者掉线
        if (init_time < GIMBAL_INIT_TIME && init_stop_time < GIMBAL_INIT_STOP_TIME &&
            !switch_is_down(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]) && !toe_is_error(DBUS_TOE))
        {
            return;
        }
        else
        {
            init_stop_time = 0;
            init_time = 0;
        }
    }

    if (control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL] == 0 || toe_is_error(DBUS_TOE))
    {
        pitch->gimbal_motor_mode = GIMBAL_MOTOR_OFF;
    }
    else if (control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL] == 1 ||
             control->gimbal_rc_ctrl->rc.s[GIMBAL_RC_PAUSE_BUTTON] == 2)
    {
        if (gimbal_command_enabled())
        {
            pitch->gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
        }
        else
        {
            pitch->gimbal_motor_mode = GIMBAL_MOTOR_OFF;
        }
    }

    // 判断进入init状态机
    if (pitch->last_gimbal_motor_mode == GIMBAL_MOTOR_OFF &&
        pitch->gimbal_motor_mode != GIMBAL_MOTOR_OFF)
    {
        pitch->gimbal_motor_mode = GIMBAL_INIT;
    }
    pitch->last_gimbal_motor_mode = pitch->gimbal_motor_mode;
}

/* 同一处更新按键当前值和上一拍值。指令模块在下一拍读取这些字段。 */
static void gimbal_update_operator_input(gimbal_control_t *control)
{
    control->last_press_l = control->press_l;
    control->press_l = control->gimbal_rc_ctrl->mouse.press_l;
    control->last_press_r = control->press_r;
    control->press_r = control->gimbal_rc_ctrl->mouse.press_r;
    control->lastkeyboard = control->keyboard;
    control->keyboard = control->gimbal_rc_ctrl->key.v;
    control->aim_last_press = control->aim_press;
    control->aim_press = control->gimbal_rc_ctrl->rc.s[GIMBAL_RC_PAUSE_BUTTON];
}

static void gimbal_update_feedback(gimbal_control_t *control)
{
    if (control == NULL)
    {
        return;
    }

    // 云台数据更新
    control->gimbal_pitch_motor.relative_angle = 0;
    control->gimbal_pitch_motor.absolute_angle =
        *(control->gimbal_INT_angle_point + INS_PITCH_ADDRESS_OFFSET);
    control->gimbal_pitch_motor.motor_gyro =
        *(control->gimbal_INT_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET);
    control->gimbal_yaw_motor.relative_angle =
        control->gimbal_yaw_motor.gimbal_motor_measure->last_ecd;
    control->gimbal_yaw_motor.absolute_angle = INS.YawTotalAngle;
    control->gimbal_yaw_motor.motor_gyro =
        arm_cos_f32(control->gimbal_pitch_motor.relative_angle) *
            (*(control->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET)) -
        arm_sin_f32(control->gimbal_pitch_motor.relative_angle) *
            (*(control->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET));

    gimbal_update_operator_input(control);

    // 自瞄数据获取
    control->gimbal_pitch_motor.last_self_aim_pitch_angle =
        control->gimbal_pitch_motor.self_aim_pitch_angle;
    control->gimbal_pitch_motor.self_aim_pitch_angle = Self_aim_data->pitch / PI * 180;
    control->gimbal_yaw_motor.last_self_aim_yaw_angle =
        control->gimbal_yaw_motor.self_aim_yaw_angle;
    control->gimbal_yaw_motor.self_aim_yaw_angle = Self_aim_data->yaw / PI * 180;
}

static void gimbal_update_pitch_reference(gimbal_control_t *control)
{
    gimbal_motor_t *pitch = &control->gimbal_pitch_motor;
#if GIMBAL_RC_INPUT_ENABLED
    static int16_t pitch_channel = 0;
    rc_deadband_limit(control->gimbal_rc_ctrl->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);
#endif

    if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO &&
        gimbal_command_auto_aim_enabled() == 1)
    {
        if (pitch->self_aim_pitch_angle == 0)
        {
            pitch->absolute_angle_set +=
                pitch_channel * PITCH_RC_SEN + control->gimbal_rc_ctrl->mouse.y * PITCH_MOUSE_SEN;
        }
        else
        {
            pitch->absolute_angle_set =
                pitch->self_aim_pitch_angle;
        }
        if (pitch->absolute_angle_set < -26)
        {
            pitch->absolute_angle_set = -26;
        }
        else if (pitch->absolute_angle_set > 15)
        {
            pitch->absolute_angle_set = 15;
        }
        else
        {
            pitch->absolute_angle_set =
                pitch->absolute_angle_set;
        }
    }
    else if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO &&
             gimbal_command_auto_aim_enabled() == 0)
    {
        pitch->absolute_angle_set +=
            pitch_channel * PITCH_RC_SEN + control->gimbal_rc_ctrl->mouse.y * PITCH_MOUSE_SEN;
        if (pitch->absolute_angle_set < -26)
        {
            pitch->absolute_angle_set = -26;
        }
        else if (pitch->absolute_angle_set > 15)
        {
            pitch->absolute_angle_set = 15;
        }
        else
        {
            pitch->absolute_angle_set =
                pitch->absolute_angle_set;
        }
    }
    /* 初始化时使用固定归中参考。 */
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
    else if (pitch->absolute_angle > 90.0f ||
             pitch->absolute_angle < -90.0f)
    {
        pitch->given_current = 0;
        PID_clear(&pitch->gimbal_motor_angle_pid);
        PID_clear(&pitch->gimbal_motor_gyro_pid);
    }
    else if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO ||
             pitch->gimbal_motor_mode == GIMBAL_INIT)
    {
        PID_calc(&pitch->gimbal_motor_angle_pid,
                 pitch->absolute_angle,
                 pitch->absolute_angle_set);
        PID_calc(&pitch->gimbal_motor_gyro_pid,
                 pitch->motor_gyro,
                 gimbal_control.gimbal_pitch_motor.gimbal_motor_angle_pid.out);
        pitch->given_current =
            (int16_t)(pitch->gimbal_motor_gyro_pid.out);
    }
}

chassis_data_t *get_chassis_data_point(void)
{
    return &chassis_data;
}

gimbal_control_t *get_gimbal_data(void)
{
    return &gimbal_control;
}
