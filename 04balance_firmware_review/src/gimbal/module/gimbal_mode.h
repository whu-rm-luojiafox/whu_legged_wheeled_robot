#ifndef GIMBAL_MODE_H
#define GIMBAL_MODE_H

#include "firmware_types.h"

typedef enum
{
    GIMBAL_MOTOR_OFF = 0, // 电机原始值控制
    GIMBAL_MOTOR_GYRO,    // 电机陀螺仪角度控制
    GIMBAL_MOTOR_DEBUG,   // 专门调试云台，底盘电机失能
    GIMBAL_INIT,          // 电机初始化
} gimbal_motor_mode_e;

/* 模式持久状态只保存初始化计时，不依赖任务或板级对象。 */
typedef struct
{
    uint16_t init_time;
    uint16_t init_stop_time;
} gimbal_mode_state_t;

void gimbal_mode_state_reset(gimbal_mode_state_t *state);
/* last 为上一拍模式，返回本拍模式；调用方随后把 last 更新为返回值。 */
gimbal_motor_mode_e gimbal_mode_update(gimbal_mode_state_t *state, gimbal_motor_mode_e current,
                                       gimbal_motor_mode_e last, fp32 absolute_angle_deg,
                                       uint8_t mode_switch, uint8_t pause_switch,
                                       uint8_t command_enabled, uint8_t remote_error);

#endif
