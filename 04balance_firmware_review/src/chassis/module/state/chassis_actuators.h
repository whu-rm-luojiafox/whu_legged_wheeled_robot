#ifndef CHASSIS_ACTUATORS_H
#define CHASSIS_ACTUATORS_H

#include "chassis_state.h"

/* 每拍的执行器状态与输出。 */
typedef struct
{
    chassis_motor_mode_e motor_mode, last_motor_mode;

    bool_t offline_flag;

    fp32 position;
    fp32 init_position;
    fp32 position_offset;

    fp32 velocity;

    fp32 torque_out, torque_get;
    fp32 velocity_set;
    bool_t velocity_native; /* 摆腿阶段请求原生速度模式。 */
    fp32 max_torque, min_torque;
} joint_motor_t;

typedef struct
{
    chassis_motor_mode_e motor_mode, last_motor_mode;

    bool_t offline_flag;

    fp32 distance, last_position, position, turns;
    fp32 speed, speed_kf;
    fp32 torque_out, torque_get;
    fp32 last_control_torque;
} foot_motor_t;

#endif
