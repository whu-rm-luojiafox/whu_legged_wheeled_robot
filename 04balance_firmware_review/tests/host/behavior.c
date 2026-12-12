/* 独立行为回放。每拍重新填入普通目标，检查覆盖时机和返回交接。 */
#include "chassis_climb.h"
#include "chassis_collision.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static chassis_command_t command;
static chassis_posture_info_t posture;
static chassis_mode_state_t mode = {.chassis_mode = ENABLE_CHASSIS,
                                    .chassis_balancing_mode = BALANCING_READY,
                                    .sport_mode = NORMAL_MOVING_MODE};
static chassis_odometry_t odom = {.sample_valid = 1u, .fusion_valid = 1u};
static chassis_behavior_input_t input = {.mode = &mode,
                                         .command = &command,
                                         .posture = &posture,
                                         .odometry = &odom,
                                         .both_ground = 1u,
                                         .balancing = 1u,
                                         .dt_s = .004f};

static chassis_reference_t climb_sample(uint32_t ms, float length_m, float pitch_rad, uint8_t pressed,
                                        climb_state_e expected)
{
    chassis_reference_t ref = {
        .height_m = .24f, .left_m = .23f, .right_m = .25f, .speed_m_s = .3f, .lock = 1u, .lock_state = 1u};
    input.now_ms = ms;
    command.climb_flag = pressed;
    posture.chassis_posture_L.leg_length = posture.chassis_posture_R.leg_length = length_m;
    posture.pitch_angle = pitch_rad;
    chassis_climb_update(&input, &ref);
    assert(chassis_climb_get_state() == expected);
    return ref;
}

static void test_climb(void)
{
    /* 上电长按不触发。 */
    climb_sample(1, .24f, 0, 1, CLIMB_IDLE);
    climb_sample(2, .24f, 0, 0, CLIMB_IDLE);
    climb_sample(10, .24f, 0, 1, CLIMB_READY);
    climb_sample(11, .24f, 0, 0, CLIMB_READY);
    climb_sample(31, .24f, 0, 0, CLIMB_EXTEND);
    climb_sample(931, .40f, 0, 0, CLIMB_EXTEND);
    climb_sample(1031, .40f, 0, 0, CLIMB_APPROACH);
    climb_sample(1032, .39f, .24f, 0, CLIMB_APPROACH);
    chassis_reference_t ref = climb_sample(1132, .39f, .24f, 0, CLIMB_PULL_UP);
    assert(ref.speed_m_s == 0 && ref.left_m == .39f && !ref.lock && chassis_climb_is_length_only());
    climb_sample(1422, .14f, 0, 0, CLIMB_PULL_UP);
    climb_sample(1432, .14f, 0, 0, CLIMB_STAND_UP);
    climb_sample(1932, .24f, 0, 0, CLIMB_STAND_UP);
    climb_sample(2132, .24f, 0, 0, CLIMB_FINISHED);
    climb_sample(2133, .24f, 0, 0, CLIMB_FINISHED);
    climb_sample(2333, .24f, 0, 0, CLIMB_RETURN_NORMAL);
    ref = climb_sample(3833, .24f, 0, 0, CLIMB_IDLE);
    assert(fabsf(ref.left_m - .23f) < 1e-6f && fabsf(ref.right_m - .25f) < 1e-6f);

    /* 观测异常进入保持。持续按键不能触发下一轮。 */
    climb_sample(4000, .24f, 0, 1, CLIMB_READY);
    ref = climb_sample(4001, NAN, 0, 1, CLIMB_ABORT);
    assert(ref.left_m == .24f && ref.right_m == .24f && ref.speed_m_s == 0);
    climb_sample(4002, .24f, 0, 1, CLIMB_ABORT);
    climb_sample(4302, .24f, 0, 1, CLIMB_RETURN_NORMAL);
    climb_sample(5802, .24f, 0, 1, CLIMB_IDLE);
    climb_sample(5803, .24f, 0, 1, CLIMB_IDLE);
    climb_sample(5804, .24f, 0, 0, CLIMB_IDLE);
    climb_sample(5805, .24f, 0, 1, CLIMB_READY);
    climb_sample(5806, .24f, 0, 0, CLIMB_READY);
    ref = climb_sample(5807, .24f, 0, 1, CLIMB_RETURN_NORMAL);
    assert(ref.left_m == .23f && ref.right_m == .25f);
    climb_sample(7307, .24f, 0, 0, CLIMB_IDLE);
}

static void test_collision(void)
{
    chassis_collision_t state = {0};
    chassis_reference_t ref = {0};
    command = (chassis_command_t){0};
    for (int i = 0; i < 80; ++i)
        chassis_collision_update(&state, &input, &ref);

    odom.forward_accel_m_s2 = -6.0f;
    chassis_collision_update(&state, &input, &ref);
    assert(state.state == COLLISION_IDLE);
    chassis_collision_update(&state, &input, &ref);
    assert(state.state == COLLISION_RETREAT && state.events == 1 && ref.speed_m_s < 0);
    assert(ref.speed_owner == REF_COLLISION && !ref.lock);
    odom.fusion_valid = 0;
    chassis_collision_update(&state, &input, &ref);
    assert(state.state == COLLISION_HOLD && ref.speed_m_s == 0);
    odom.fusion_valid = 1;
    odom.forward_accel_m_s2 = 0;
    for (int i = 0; i < 51; ++i)
        chassis_collision_update(&state, &input, &ref);
    assert(state.state == COLLISION_IDLE && state.events == 1);

    /* 持续顶推先制动。满足制动条件的当拍就输出退离目标。 */
    odom.forward_accel_m_s2 = -1.6f;
    for (int i = 0; i < 110 && state.state == COLLISION_IDLE; ++i)
    {
        ref.speed_m_s = .3f;
        chassis_collision_update(&state, &input, &ref);
    }
    assert(state.state == COLLISION_BRAKE && state.events == 2);
    odom.forward_accel_m_s2 = 0;
    for (int i = 0; i < 35 && state.state == COLLISION_BRAKE; ++i)
        chassis_collision_update(&state, &input, &ref);
    assert(state.state == COLLISION_RETREAT && ref.speed_m_s < 0);
    odom.distance_m = -.21f;
    chassis_collision_update(&state, &input, &ref);
    assert(state.state == COLLISION_HOLD && ref.speed_m_s == 0);
}

int main(void)
{
    test_climb();
    test_collision();
    puts("PASS climb, abort, cancel, impact, brake, retreat and release");
}
