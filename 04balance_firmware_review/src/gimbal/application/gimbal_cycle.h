#ifndef GIMBAL_CYCLE_H
#define GIMBAL_CYCLE_H

#include "gimbal_command.h"
#include "gimbal_motion_cycle.h"
#include "gimbal_operator.h"
#include "gimbal_state.h"

typedef struct
{
    float pitch_angle_deg;
    float yaw_total_angle_deg;
    float gyro_y_rad_s, gyro_z_rad_s;
} gimbal_imu_sample_t;

typedef struct
{
    uint8_t mode;
    float yaw_rad, pitch_rad;
} gimbal_aim_sample_t;

typedef struct
{
    uint8_t remote_error;
    gimbal_imu_sample_t imu;
    gimbal_aim_sample_t aim;
    gimbal_operator_input_t operator_input;
    gimbal_shoot_snapshot_t shoot;
} gimbal_cycle_input_t;

typedef struct
{
    int16_t pitch_current;
} gimbal_cycle_output_t;

typedef struct
{
    gimbal_control_t control;
    gimbal_mode_state_t mode;
    gimbal_operator_state_t operator;
    chassis_data_t command;
    gimbal_motion_cycle_t motion_cycle;
    gimbal_motion_publication_t motion_publication;
    gimbal_public_state_t public_state;
    uint32_t tx_sequence;
} gimbal_cycle_state_t;

/* 拍末交给通信任务的统一帧：控制命令、运动快照和当拍判断来自同一拍。 */
typedef struct
{
    chassis_data_t command;
    gimbal_motion_publication_t motion;
    gimbal_motion_tx_report_t report;
    uint32_t cycle_ms;
    uint32_t sequence;
    uint8_t valid;
} gimbal_tx_frame_t;

void gimbal_cycle_init_state(gimbal_cycle_state_t *state, const gimbal_imu_sample_t *imu,
                             const gimbal_aim_sample_t *aim);
void gimbal_cycle_step(gimbal_cycle_state_t *state, const gimbal_cycle_input_t *input,
                       gimbal_cycle_output_t *output);
void gimbal_cycle_finalize(gimbal_cycle_state_t *state, gimbal_motion_input_t motion_before,
                           gimbal_motion_input_t motion_after, uint32_t now_ms,
                           gimbal_tx_frame_t *frame);

#endif
