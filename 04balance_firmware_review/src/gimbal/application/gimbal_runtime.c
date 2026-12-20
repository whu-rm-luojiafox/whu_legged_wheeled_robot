#include "gimbal_runtime.h"
#include "gimbal_cycle.h"
#include "gimbal_link_tx.h"
#include "gimbal_remote_motion.h"
#include "can_receive.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "ins_task.h"
#include "main.h"
#include "self_aim.h"
#include "shoot.h"

/* 任务边界保留可观察符号；周期核心只通过显式参数访问这些状态。 */
gimbal_cycle_state_t gimbal_cycle_state;
static gimbal_public_state_t published_state;
static gimbal_remote_snapshot_t runtime_remote;
static gimbal_cycle_input_t cycle_input;
static gimbal_cycle_output_t cycle_output;
static gimbal_tx_frame_t tx_frame;

static void gimbal_runtime_read_sensors(gimbal_imu_sample_t *imu, gimbal_aim_sample_t *aim)
{
    const float *angles = ins_get_angles();
    const float *gyro = get_gyro_data_point();
    const InputData *self_aim = get_selfaim_data();

    imu->pitch_angle_deg = angles[INS_PITCH_ADDRESS_OFFSET];
    imu->yaw_total_angle_deg = INS.YawTotalAngle;
    imu->gyro_y_rad_s = gyro[INS_GYRO_Y_ADDRESS_OFFSET];
    imu->gyro_z_rad_s = gyro[INS_GYRO_Z_ADDRESS_OFFSET];

    aim->mode = self_aim != 0 ? self_aim->mode : 0u;
    aim->yaw_rad = self_aim != 0 ? self_aim->yaw : 0.0f;
    aim->pitch_rad = self_aim != 0 ? self_aim->pitch : 0.0f;
}

static void gimbal_runtime_publish_state(const gimbal_public_state_t *state)
{
    taskENTER_CRITICAL();
    published_state = *state;
    taskEXIT_CRITICAL();
}

void gimbal_state_snapshot(gimbal_public_state_t *state)
{
    if (state == 0)
        return;

    taskENTER_CRITICAL();
    *state = published_state;
    taskEXIT_CRITICAL();
}

void gimbal_runtime_init(void)
{
    gimbal_imu_sample_t imu;
    gimbal_aim_sample_t aim;
    gimbal_runtime_read_sensors(&imu, &aim);

    gimbal_cycle_init_state(&gimbal_cycle_state, &imu, &aim);
    shoot_init();
    gimbal_link_tx_init();
    gimbal_runtime_publish_state(&gimbal_cycle_state.public_state);
}

void gimbal_runtime_step(void)
{
    gimbal_remote_snapshot(&runtime_remote);

    gimbal_runtime_read_sensors(&cycle_input.imu, &cycle_input.aim);
    gimbal_operator_update(&gimbal_cycle_state.operator, &runtime_remote.input,
                           &cycle_input.operator_input);
    cycle_input.remote_error = toe_is_error(DBUS_TOE);

    const shoot_control_t *shoot = shoot_step(&cycle_input.operator_input, cycle_input.aim.mode);
    cycle_input.shoot.mode = shoot->shoot_mode;
    cycle_input.shoot.friction_speed_set = shoot->friction_right_speed_set;

    const gimbal_motion_input_t motion_before = runtime_remote.motion;
    gimbal_cycle_step(&gimbal_cycle_state, &cycle_input, &cycle_output);
    const gimbal_motion_input_t motion_after = gimbal_remote_motion_sample();
    const uint32_t now_ms = HAL_GetTick();
    gimbal_cycle_finalize(&gimbal_cycle_state, motion_before, motion_after, now_ms, &tx_frame);

    shoot = shoot_step(&cycle_input.operator_input, cycle_input.aim.mode);
    CAN_cmd_gimbal(0, -cycle_output.pitch_current, 0, 0);
    CAN_cmd_chassis(shoot->shoot_left_given_current, shoot->shoot_right_given_current, 0, 0);
    gimbal_link_tx_publish(&tx_frame);
    gimbal_runtime_publish_state(&gimbal_cycle_state.public_state);
}
