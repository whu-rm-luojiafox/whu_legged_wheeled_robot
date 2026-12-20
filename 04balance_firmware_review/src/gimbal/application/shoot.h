#ifndef SHOOT_H
#define SHOOT_H
#include "can_receive.h"
#include "pid.h"
#include "gimbal_operator.h"
#include "robot_link_types.h"

#define FRICTION_SPEED_PID_KP        7.0f
#define FRICTION_SPEED_PID_KI        0.0001f
#define FRICTION_SPEED_PID_KD        4.0f
#define FRICTION_SPEED_PID_MAX_OUT   30000.0f
#define FRICTION_SPEED_PID_MAX_IOUT  5000.0f

#define FRICTION_CURRENT_PID_KP        0.8f
#define FRICTION_CURRENT_PID_KI        0.15f
#define FRICTION_CURRENT_PID_KD        5.0f
#define FRICTION_CURRENT_PID_MAX_OUT   30000.0f
#define FRICTION_CURRENT_PID_MAX_IOUT  10000.0f

typedef struct
{
    shoot_mode_e shoot_mode;
    const motor_measure_t *friction_motor_measure[2];
    pid_type_def friction_left_motor_speed_pid;
    pid_type_def friction_right_motor_speed_pid;
    pid_type_def friction_left_motor_current_pid;
    pid_type_def friction_right_motor_current_pid;
    fp32 friction_left_last_speed;
    fp32 friction_right_last_speed;
    fp32 friction_left_speed;
    fp32 friction_right_speed;
    fp32 friction_left_speed_set;
    fp32 friction_right_speed_set;
    int16_t shoot_left_given_current;
    int16_t shoot_right_given_current;
    bool_t fire_left, last_fire_left;
    bool_t fire_trigger, last_fire_trigger;
    uint8_t friction_switch, last_friction_switch;
    uint8_t key_friction_toggle, last_key_friction_toggle;
    uint8_t friction_speed_down, last_friction_speed_down;
    uint8_t friction_speed_up, last_friction_speed_up;
    int32_t time_cnt;
    int8_t continue_flag;
    uint8_t friction_speed_set_state;
    uint8_t fric_flag;
} shoot_control_t;

void shoot_init(void);
const shoot_control_t *shoot_step(const gimbal_operator_input_t *input, uint8_t self_aim_mode);

#endif
