#ifndef GIMBAL_COMMAND_H
#define GIMBAL_COMMAND_H

#include <stdint.h>
#include "gimbal_operator.h"
#include "robot_link_types.h"

typedef struct
{
    float yaw_angle_deg;
    float yaw_gyro_rad_s;
    float pitch_angle_deg;
    float self_aim_yaw_angle_deg;
    uint8_t self_aim_mode;
} gimbal_command_feedback_t;

typedef struct
{
    shoot_mode_e mode;
    float friction_speed_set;
} gimbal_shoot_snapshot_t;

/* 初始化或重开一块工作指令。工作帧由周期状态持有。 */
void gimbal_command_init(chassis_data_t *command);

/* 将本拍逻辑操作者输入、上一拍姿态反馈和射击状态合成为底盘指令。
 * 不读取设备、全局状态或时间。 */
void gimbal_command_update(const gimbal_operator_input_t *input,
                           const gimbal_command_feedback_t *feedback,
                           const gimbal_shoot_snapshot_t *shoot,
                           chassis_data_t *command);

#endif
