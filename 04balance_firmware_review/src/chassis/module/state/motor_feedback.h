#ifndef MOTOR_FEEDBACK_H
#define MOTOR_FEEDBACK_H
#include "firmware_types.h"

typedef struct
{
    float position_rad, velocity_rad_s, torque_nm;
    uint32_t sequence, received_ms;
    uint8_t state;
} joint_feedback_t;

typedef struct
{
    int16_t speed_rpm, current_raw;
    uint32_t received_tick;
} wheel_feedback_t;

typedef struct
{
    joint_feedback_t joint[4];
    wheel_feedback_t wheel[2];
    float yaw_deg;
    uint32_t yaw_tick;
    uint32_t now_ms, now_tick;
} motor_feedback_t;
#endif
