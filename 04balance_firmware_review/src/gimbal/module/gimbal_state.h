#ifndef GIMBAL_STATE_H
#define GIMBAL_STATE_H

#include "firmware_types.h"
#include "pid.h"
#include "gimbal_mode.h"

/* 云台板只驱动俯仰电机；偏航角由底盘关节执行，本板只接收姿态反馈。 */
typedef struct
{
    pid_type_def gimbal_motor_angle_pid;
    pid_type_def gimbal_motor_gyro_pid;
    gimbal_motor_mode_e gimbal_motor_mode;
    gimbal_motor_mode_e last_gimbal_motor_mode;

    fp32 absolute_angle;
    fp32 absolute_angle_set;
    fp32 motor_gyro;
    int16_t given_current;
    float self_aim_pitch_angle;
} gimbal_pitch_motor_t;

typedef struct
{
    fp32 absolute_angle;
    fp32 motor_gyro;
    float self_aim_yaw_angle;
} gimbal_yaw_feedback_t;

struct gimbal_control
{
    gimbal_pitch_motor_t gimbal_pitch_motor;
    gimbal_yaw_feedback_t gimbal_yaw_feedback;
};
typedef struct gimbal_control gimbal_control_t;

typedef struct
{
    float yaw_angle_deg;
    float pitch_angle_deg;
    gimbal_motor_mode_e pitch_mode;
    uint8_t auto_aim_enabled;
    uint32_t sequence;
} gimbal_public_state_t;

#endif
