#include "gimbal_command.h"
#include "gimbal_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    gimbal_operator_input_t input = {.valid = 1u, .command_enabled = 1u, .mode_switch = 1u};
    gimbal_command_feedback_t feedback = {
        .yaw_angle_deg = 10.0f, .yaw_gyro_rad_s = 0.5f, .pitch_angle_deg = 5.0f};
    gimbal_shoot_snapshot_t shoot = {.mode = SHOOT_READY_FRIC, .friction_speed_set = 100.0f};
    chassis_data_t command = {0};

    gimbal_command_init(&command);
    assert(command.high_set == 0.19f);
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.chassis_mode == CHASSIS_MOVE_ON);
    assert(command.shoot_mode_rc == SHOOT_READY_FRIC && command.fric_flag == 1u);
    assert(command.fric_speed_set == 100.0f && command.auto_flag == 0u);
    assert(command.yaw_angle == 10.0f && command.yaw_gyro == 0.5f && command.pitch_angle == 5.0f);

    input.vx_channel = 100;
    input.vy_channel = 50;
    input.wz_channel = 100;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(fabsf(command.vx_set - 2.0f) < 1e-6f);
    assert(fabsf(command.vy_set + 1.0f) < 1e-6f);
    assert(fabsf(command.wz_set + 2.0f) < 1e-6f);
    input.vx_channel = input.vy_channel = input.wz_channel = 0;

    input.key_forward = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.vx_set == 2.0f);
    input.key_forward = 0u;
    input.key_turn_left = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.wz_set == 8.0f);
    input.key_turn_left = 0u;
    input.key_forward = 1u;
    input.key_boost = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.vx_set == 2.2f);

    input.key_forward = 0u;
    input.key_boost = 0u;
    input.key_height_reset = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.high_set == 0.19f);
    input.key_height_reset = 0u;
    input.key_height_up = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(fabsf(command.high_set - 0.19015f) < 1e-6f);
    input.key_height_up = 0u;
    input.key_height_down = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(fabsf(command.high_set - 0.19f) < 1e-6f);
    command.high_set = .17f;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.high_set == .17f);

    input.key_height_down = 0u;
    input.key_jump = 1u;
    input.key_climb = 1u;
    input.key_recovery = 1u;
    input.key_ui_init = 1u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.jump_flag && command.climb_flag && command.recovery_flag && command.ui_init_flag);

    /* 自瞄目标围绕当前目标选最近等价角，模式开关和使能只来自显式输入。 */
    input.key_jump = input.key_climb = input.key_recovery = input.key_ui_init = 0u;
    input.auto_aim_enabled = 1u;
    feedback.self_aim_mode = 1u;
    feedback.self_aim_yaw_angle_deg = -170.0f;
    command.yaw_angle_set = 170.0f;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(fabsf(command.yaw_angle_set - 190.0f) < 0.001f);
    assert(command.auto_flag == 1u);

    input.mode_switch = 0u;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.chassis_mode == CHASSIS_MODE_OFF);
    assert(command.high_set == 0.19f);
    assert(fabsf(command.yaw_angle_set - 10.0f) < 0.001f);

    input.mode_switch = 2u;
    input.command_enabled = 0u;
    shoot.mode = SHOOT_STOP;
    shoot.friction_speed_set = 0.0f;
    gimbal_command_update(&input, &feedback, &shoot, &command);
    assert(command.chassis_mode == CHASSIS_MODE_DEBUG);
    assert(command.fric_flag == 0u && command.fric_speed_set == 0.0f);

    puts("PASS gimbal command mapping, height, flags and yaw reference from explicit inputs");
    return 0;
}
