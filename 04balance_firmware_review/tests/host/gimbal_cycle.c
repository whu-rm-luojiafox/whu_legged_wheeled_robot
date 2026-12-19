#include "gimbal_cycle.h"
#include "gimbal_task.h"
#include "gimbal_command.h"
#include "gimbal_link_tx.h"
#include "gimbal_motion_runtime.h"
#include "gimbal_remote_motion.h"
#include "cmsis_os.h"
#include "can_receive.h"
#include "ins_task.h"
#include "main.h"
#include "remote_control.h"
#include "self_aim.h"
#include "shoot.h"
#include "user_lib.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

uint32_t mock_ms, locks, notifications;
INS_t INS;
static float angles[3];
static float gyro[3];
static InputData aim;
static remote_input_t remote;
static uint8_t toe_error;
static int16_t gimbal_current, chassis_current[4];
static unsigned can_gimbal_calls, can_chassis_calls;
static shoot_control_t shoot;

uint32_t HAL_GetTick(void) { return mock_ms; }
void remote_input_read(remote_input_t *sample) { *sample = remote; }
void gimbal_motion_runtime_init(void) {}
void gimbal_motion_runtime_publish(chassis_data_t *command, gimbal_motion_input_t source)
{
    (void)source;
    command->operator_motion_inhibited = 0;
}
gimbal_motion_input_t gimbal_remote_motion_sample(void) { return (gimbal_motion_input_t){0}; }
void shoot_Init(void) {}
const shoot_control_t *shoot_control_loop(const remote_input_t *input, uint8_t auto_aim_enabled)
{
    (void)input;
    (void)auto_aim_enabled;
    shoot.shoot_left_given_current = -11;
    shoot.shoot_right_given_current = 12;
    shoot.shoot_mode = SHOOT_STOP;
    shoot.friction_right_speed_set = 0.0f;
    return &shoot;
}
uint8_t toe_is_error(uint8_t toe) { (void)toe; return toe_error; }
void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t left, int16_t right)
{
    (void)yaw; (void)left; (void)right;
    gimbal_current = pitch;
    ++can_gimbal_calls;
}
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    chassis_current[0] = motor1;
    chassis_current[1] = motor2;
    chassis_current[2] = motor3;
    chassis_current[3] = motor4;
    ++can_chassis_calls;
}
INS_t *ins_get_state(void) { return &INS; }
const float *ins_get_angles(void) { return angles; }
const float *get_gyro_data_point(void) { return gyro; }
InputData *get_selfaim_data(void) { return &aim; }
float fp32_constrain(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static void reset_remote(void)
{
    memset(&remote, 0, sizeof remote);
    remote.valid = 1u;
    remote.online = 1u;
    remote.capabilities = REMOTE_INPUT_CAP_CHANNELS | REMOTE_INPUT_CAP_SWITCHES |
                          REMOTE_INPUT_CAP_MOUSE | REMOTE_INPUT_CAP_KEYBOARD;
    remote.channel_mask = 0x1Fu;
    remote.switch_mask = 0x1Fu;
    remote.rc.s[0] = 1u;
    for (unsigned i = 0; i < REMOTE_INPUT_CHANNEL_COUNT; ++i)
        remote.rc.ch[i] = 0;
    remote.rc.ch[0] = 0;
    remote.rc.ch[1] = 0;
}

int main(void)
{
    gimbal_public_state_t state;
    chassis_data_t frame;

    memset(&aim, 0, sizeof aim);
    memset(&shoot, 0, sizeof shoot);
    memset(&INS, 0, sizeof INS);
    angles[0] = 10.0f;
    angles[1] = 0.0f;
    gyro[0] = 0.0f;
    gyro[1] = 0.0f;
    gyro[2] = 0.0f;
    reset_remote();
    remote.sample_ms = 1u;
    INS.YawTotalAngle = 12.0f;

    gimbal_cycle_init();
    assert(can_gimbal_calls == 0u && can_chassis_calls == 0u);
    gimbal_state_snapshot(&state);
    assert(state.pitch_mode == GIMBAL_MOTOR_OFF && state.sequence == 1u);
    assert(state.yaw_angle_deg == 12.0f && state.pitch_angle_deg == 0.0f);

    remote.sample_ms = 2u;
    gimbal_cycle_step(&remote);
    gimbal_state_snapshot(&state);
    assert(state.pitch_mode == GIMBAL_INIT);
    assert(can_gimbal_calls == 1u && can_chassis_calls == 1u);
    assert(chassis_current[0] == -11 && chassis_current[1] == 12);

    /* 模式状态独立后，初始化保持 100 个稳定周期再进入陀螺模式。 */
    for (unsigned i = 0; i < GIMBAL_INIT_STOP_TIME; ++i)
        gimbal_cycle_step(&remote);
    gimbal_state_snapshot(&state);
    assert(state.pitch_mode == GIMBAL_MOTOR_GYRO);
    assert(gimbal_link_tx_snapshot(&frame) > 0u);
    assert(frame.chassis_mode == CHASSIS_MODE_ON);
    assert(frame.yaw_angle == 12.0f && frame.pitch_angle == 0.0f);

    remote.rc.s[0] = 0u;
    remote.sample_ms = 150u;
    gimbal_cycle_step(&remote);
    gimbal_state_snapshot(&state);
    assert(state.pitch_mode == GIMBAL_MOTOR_OFF);
    assert(gimbal_current == 0);
    gimbal_link_tx_snapshot(&frame);
    assert(frame.chassis_mode == CHASSIS_MODE_OFF);

    /* 重新初始化恢复模式计时、键控使能和发布状态。 */
    remote.rc.s[0] = 1u;
    gimbal_cycle_init();
    gimbal_state_snapshot(&state);
    assert(state.pitch_mode == GIMBAL_MOTOR_OFF && state.sequence == 1u);
    gimbal_cycle_step(&remote);
    gimbal_state_snapshot(&state);
    assert(state.pitch_mode == GIMBAL_INIT);
    assert(locks == 0u);

    puts("PASS full gimbal cycle replay, mode progression, reset and complete link publication");
    return 0;
}
