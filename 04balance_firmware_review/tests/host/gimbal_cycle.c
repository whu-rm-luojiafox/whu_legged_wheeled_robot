#include "gimbal_cycle.h"
#include "gimbal_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static gimbal_cycle_state_t state;
static gimbal_cycle_input_t input;
static gimbal_cycle_output_t output;
static gimbal_tx_frame_t tx;

static remote_input_t default_remote(void)
{
    remote_input_t remote = {0};
    remote.valid = 1u;
    remote.online = 1u;
    remote.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                          REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD;
    remote.channel_mask = 0x1Fu;
    remote.switch_mask = 0x1Fu;
    remote.rc.s[GIMBAL_MODE_CHANNEL] = 1u;
    return remote;
}

static void cycle_once(const remote_input_t *remote, const gimbal_imu_sample_t *imu,
                       const gimbal_aim_sample_t *aim, gimbal_motion_input_t motion)
{
    input.imu = *imu;
    input.aim = *aim;
    input.remote_error = 0u;
    input.shoot = (gimbal_shoot_snapshot_t){.mode = SHOOT_STOP, .friction_speed_set = 0.0f};
    gimbal_operator_update(&state.operator, remote, &input.operator_input);
    gimbal_cycle_step(&state, &input, &output);
    gimbal_cycle_finalize(&state, motion, motion, motion.received_ms, &tx);
}

int main(void)
{
    gimbal_imu_sample_t imu = {.yaw_total_angle_deg = 12.0f};
    gimbal_aim_sample_t aim = {0};
    remote_input_t remote = default_remote();
    gimbal_motion_input_t motion = {0};

    gimbal_cycle_init_state(&state, &imu, &aim);
    assert(state.public_state.sequence == 1u);
    assert(state.public_state.pitch_mode == GIMBAL_MOTOR_OFF);
    assert(state.public_state.yaw_angle_deg == 12.0f);

    cycle_once(&remote, &imu, &aim, motion);
    assert(state.public_state.pitch_mode == GIMBAL_INIT);
    assert(state.command.yaw_angle == 12.0f);
    assert(output.pitch_current == state.control.gimbal_pitch_motor.given_current);

    /* 100 个稳定周期后从 INIT 进入 GYRO。 */
    for (unsigned i = 0; i < GIMBAL_INIT_STOP_TIME; ++i)
        cycle_once(&remote, &imu, &aim, motion);
    assert(state.public_state.pitch_mode == GIMBAL_MOTOR_GYRO);

    /* 自动瞄准目标从上一拍姿态反馈进入指令；模式只显式来自输入。 */
    remote.mouse.press_r = 1u;
    aim.mode = 1u;
    aim.yaw_rad = 100.0f / GIMBAL_RAD_TO_DEG;
    cycle_once(&remote, &imu, &aim, motion);
    cycle_once(&remote, &imu, &aim, motion);
    assert(state.operator.auto_aim_enabled == 1u);
    assert(fabsf(state.command.yaw_angle_set - 100.0f) < 0.001f);
    assert(state.command.auto_flag == 1u);

    /* 运动保护在周期末统一组合：先等待回中，再允许运动；跨样本则抑制。 */
    motion = gimbal_motion_observe(motion, 1u, 1u, 500u);
    for (unsigned i = 0; i < 3u; ++i)
        cycle_once(&remote, &imu, &aim, motion);
    assert(state.motion_publication.seen);
    assert(tx.report.blockers == 0u);
    assert(tx.command.operator_motion_inhibited == 0u);
    assert(tx.command.chassis_mode == CHASSIS_MOVE_ON);
    assert(tx.valid && tx.sequence == state.tx_sequence);

    gimbal_motion_input_t next = gimbal_motion_observe(motion, 1u, 1u, 501u);
    gimbal_cycle_finalize(&state, motion, next, 501u, &tx);
    assert(tx.command.operator_motion_inhibited == 1u);
    assert(tx.report.blockers & GIMBAL_MOTION_INPUT_CHANGED);
    assert(tx.cycle_ms == 501u);

    /* 发布序号可以回绕到零；有效标志独立于序号。 */
    state.tx_sequence = UINT32_MAX;
    gimbal_cycle_finalize(&state, motion, motion, 502u, &tx);
    assert(tx.valid && tx.sequence == 0u && state.tx_sequence == 0u);

    /* 重新初始化不依赖旧状态或旧计时。 */
    imu.yaw_total_angle_deg = 30.0f;
    aim.mode = 0u;
    aim.yaw_rad = 0.0f;
    gimbal_cycle_init_state(&state, &imu, &aim);
    assert(state.public_state.pitch_mode == GIMBAL_MOTOR_OFF);
    assert(state.public_state.sequence == 1u);
    assert(state.public_state.yaw_angle_deg == 30.0f);
    assert(state.operator.command_enabled == 1u && state.operator.auto_aim_enabled == 0u);
    assert(!state.motion_publication.seen && state.tx_sequence == 0u);

    puts("PASS gimbal control cycle with explicit state, samples, time and reset");
    return 0;
}
