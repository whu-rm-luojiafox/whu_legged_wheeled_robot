#include "gimbal_cycle.h"
#include "gimbal_config.h"
#include "pid.h"
#include <string.h>

static const fp32 pitch_angle_pid_gains[3] = {PITCH_ANGLE_PID_KP, PITCH_ANGLE_PID_KI,
                                               PITCH_ANGLE_PID_KD};
static const fp32 pitch_gyro_pid_gains[3] = {PITCH_GYRO_PID_KP, PITCH_GYRO_PID_KI,
                                              PITCH_ANGLE_PID_KD};

static int16_t gimbal_cycle_deadband(int16_t channel, int16_t deadband)
{
    return channel > deadband || channel < -deadband ? channel : 0;
}

static void gimbal_cycle_update_feedback(gimbal_cycle_state_t *state,
                                          const gimbal_imu_sample_t *imu,
                                          const gimbal_aim_sample_t *aim)
{
    gimbal_pitch_motor_t *pitch = &state->control.gimbal_pitch_motor;
    gimbal_yaw_feedback_t *yaw = &state->control.gimbal_yaw_feedback;

    pitch->absolute_angle = imu->pitch_angle_deg;
    pitch->motor_gyro = imu->gyro_y_rad_s;
    /* 偏航编码器由底盘板采集，本板只发布 IMU 的累计偏航。 */
    yaw->absolute_angle = imu->yaw_total_angle_deg;
    yaw->motor_gyro = imu->gyro_z_rad_s;
    pitch->self_aim_pitch_angle = aim->pitch_rad * GIMBAL_RAD_TO_DEG;
    yaw->self_aim_yaw_angle = aim->yaw_rad * GIMBAL_RAD_TO_DEG;
}

static void gimbal_cycle_update_mode(gimbal_cycle_state_t *state,
                                      const gimbal_operator_input_t *input, uint8_t remote_error)
{
    gimbal_pitch_motor_t *pitch = &state->control.gimbal_pitch_motor;
    const gimbal_motor_mode_e next = gimbal_mode_update(
        &state->mode, pitch->gimbal_motor_mode, pitch->last_gimbal_motor_mode, pitch->absolute_angle,
        input->mode_switch, input->pause_switch, input->command_enabled,
        (uint8_t)(remote_error || !input->valid));
    pitch->gimbal_motor_mode = next;
    pitch->last_gimbal_motor_mode = next;
}

static void gimbal_cycle_update_pitch_reference(gimbal_cycle_state_t *state,
                                                 const gimbal_operator_input_t *input)
{
    gimbal_pitch_motor_t *pitch = &state->control.gimbal_pitch_motor;
    int16_t pitch_channel = 0;
#if GIMBAL_RC_INPUT_ENABLED
    pitch_channel = gimbal_cycle_deadband(input->pitch_channel, RC_DEADBAND);
#endif

    if (pitch->gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        if (input->auto_aim_enabled && pitch->self_aim_pitch_angle != 0.0f)
        {
            pitch->absolute_angle_set = pitch->self_aim_pitch_angle;
        }
        else
        {
            pitch->absolute_angle_set +=
                pitch_channel * PITCH_RC_SEN + input->mouse_y * PITCH_MOUSE_SEN;
        }
        if (pitch->absolute_angle_set < -26.0f)
            pitch->absolute_angle_set = -26.0f;
        else if (pitch->absolute_angle_set > 15.0f)
            pitch->absolute_angle_set = 15.0f;
    }
    else if (pitch->gimbal_motor_mode == GIMBAL_INIT)
    {
        pitch->absolute_angle_set = INIT_PITCH_SET;
    }
}

static void gimbal_cycle_update_pitch_current(gimbal_cycle_state_t *state)
{
    gimbal_pitch_motor_t *pitch = &state->control.gimbal_pitch_motor;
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
        pitch->given_current = (int16_t)pitch->gimbal_motor_gyro_pid.out;
    }
}

static void gimbal_cycle_update_public_state(gimbal_cycle_state_t *state, uint8_t auto_aim_enabled)
{
    gimbal_public_state_t *published = &state->public_state;
    published->yaw_angle_deg = state->control.gimbal_yaw_feedback.absolute_angle;
    published->pitch_angle_deg = state->control.gimbal_pitch_motor.absolute_angle;
    published->pitch_mode = state->control.gimbal_pitch_motor.gimbal_motor_mode;
    published->auto_aim_enabled = auto_aim_enabled;
    ++published->sequence;
}

void gimbal_cycle_init_state(gimbal_cycle_state_t *state, const gimbal_imu_sample_t *imu,
                             const gimbal_aim_sample_t *aim)
{
    if (state == 0)
        return;

    memset(state, 0, sizeof *state);
    gimbal_mode_state_reset(&state->mode);
    gimbal_operator_state_reset(&state->operator);
    gimbal_motion_cycle_init(&state->motion_cycle);
    gimbal_command_init(&state->command);

    gimbal_pitch_motor_t *pitch = &state->control.gimbal_pitch_motor;
    gimbal_yaw_feedback_t *yaw = &state->control.gimbal_yaw_feedback;
    pitch->gimbal_motor_mode = pitch->last_gimbal_motor_mode = GIMBAL_MOTOR_OFF;
    state->command.chassis_mode = CHASSIS_MODE_OFF;
    state->command.shoot_mode_rc = SHOOT_STOP;
    state->command.yaw_angle_set = yaw->absolute_angle;

    PID_init(&pitch->gimbal_motor_angle_pid, PID_POSITION, pitch_angle_pid_gains,
             PITCH_ANGLE_PID_MAX_OUT, PITCH_ANGLE_PID_MAX_IOUT);
    PID_init(&pitch->gimbal_motor_gyro_pid, PID_POSITION, pitch_gyro_pid_gains,
             PITCH_GYRO_PID_MAX_OUT, PITCH_GYRO_PID_MAX_IOUT);
    if (imu != 0 && aim != 0)
        gimbal_cycle_update_feedback(state, imu, aim);
    gimbal_cycle_update_public_state(state, state->operator.auto_aim_enabled);
}

void gimbal_cycle_step(gimbal_cycle_state_t *state, const gimbal_cycle_input_t *input,
                       gimbal_cycle_output_t *output)
{
    if (state == 0 || input == 0 || output == 0)
        return;

    const gimbal_command_feedback_t feedback = {
        .yaw_angle_deg = state->control.gimbal_yaw_feedback.absolute_angle,
        .yaw_gyro_rad_s = state->control.gimbal_yaw_feedback.motor_gyro,
        .pitch_angle_deg = state->control.gimbal_pitch_motor.absolute_angle,
        .self_aim_yaw_angle_deg = state->control.gimbal_yaw_feedback.self_aim_yaw_angle,
        .self_aim_mode = input->aim.mode};
    gimbal_command_update(&input->operator_input, &feedback, &input->shoot, &state->command);
    gimbal_cycle_update_mode(state, &input->operator_input, input->remote_error);
    gimbal_cycle_update_feedback(state, &input->imu, &input->aim);
    gimbal_cycle_update_pitch_reference(state, &input->operator_input);
    gimbal_cycle_update_pitch_current(state);
    gimbal_cycle_update_public_state(state, input->operator_input.auto_aim_enabled);
    output->pitch_current = state->control.gimbal_pitch_motor.given_current;
}

void gimbal_cycle_finalize(gimbal_cycle_state_t *state, gimbal_motion_input_t motion_before,
                           gimbal_motion_input_t motion_after, uint32_t now_ms,
                           gimbal_tx_frame_t *frame)
{
    if (state == 0 || frame == 0)
        return;

    gimbal_motion_publication_t active = state->motion_publication;
    gimbal_motion_publication_t next;
    if (gimbal_motion_cycle_step(&state->motion_cycle, &state->command, motion_before,
                                 motion_after, now_ms, &next))
    {
        state->motion_publication = next;
        active = next;
    }
    else
    {
        /* 本次指令计算跨过遥控样本：保留上一运动快照，但本拍帧必须显式抑制。 */
        active.motion.blockers |= GIMBAL_MOTION_INPUT_CHANGED;
    }

    const gimbal_motion_tx_report_t report =
        gimbal_motion_cycle_prepare_tx(&state->command, &active, motion_after, now_ms);
    *frame = (gimbal_tx_frame_t){
        .command = state->command,
        .motion = active,
        .report = report,
        .cycle_ms = now_ms,
        .sequence = ++state->tx_sequence,
        .valid = 1u};
}
