/* Exercise the real kinematics/contact/odometry pipeline. A spy records each KF admission. */
#include "chassis_types.h"
#include "chassis_observer.h"
#include "kalman_service.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static chassis_velocity_kf_result_t result;
static unsigned accepted;
static uint8_t quiet;

uint8_t chassis_velocity_kf_init(float initial)
{
    result = (chassis_velocity_kf_result_t){.speed_m_s = initial};
    return 1;
}
void chassis_velocity_kf_set_stationary(uint8_t stationary) { quiet = stationary; }
const chassis_velocity_kf_result_t *chassis_velocity_kf_get(void) { return &result; }
uint8_t chassis_velocity_kf_update(float accel, float wheel, float dt, uint8_t valid)
{
    if (valid)
    {
        assert(isfinite(accel) && isfinite(wheel) && dt > 0.0f);
        ++accepted;
        result.speed_m_s = wheel;
    }
    result.valid = valid;
    return valid;
}

int main(void)
{
    float angles[3] = {0}, gyro[3] = {0}, accel[3] = {0, 0, 9.81f};
    chassis_move_t c = {.chassis_INS_angle = angles, .chassis_INS_gyro = gyro, .chassis_INS_accel = accel};
    c.mode.chassis_mode = ENABLE_CHASSIS;
    c.mode.sport_mode = NORMAL_MOVING_MODE;
    c.mode.chassis_balancing_mode = BALANCING_READY;
    c.torque_info.joint_vertical_torque_L = c.torque_info.joint_vertical_torque_R = 50;
    motor_feedback_t fb = {0};
    fb.joint[0].position_rad = fb.joint[3].position_rad = -2.9f;
    fb.joint[1].position_rad = fb.joint[2].position_rad = 2.9f;
    chassis_observer_init(&c, &fb);
    const chassis_leg_jacobian_t n = {.n11 = 2, .n12 = 1, .n21 = -3, .n22 = 2};
    c.mapping_info = (mapping_info_t){
        .invJ1_L = 2, .invJ2_L = -3, .invJ3_L = 1, .invJ4_L = 2,
        .invJ1_R = 2, .invJ2_R = -3, .invJ3_R = 1, .invJ4_R = 2};
    const chassis_leg_motor_torque_t l = chassis_leg_map_wrench(n, 55, 1, 0);
    const chassis_leg_motor_torque_t r = chassis_leg_map_wrench(n, 47, 2, 1);
    fb.joint[0].torque_nm = l.support_first_nm + l.balance_first_nm;
    fb.joint[1].torque_nm = l.support_second_nm + l.balance_second_nm;
    fb.joint[3].torque_nm = r.support_first_nm + r.balance_first_nm;
    fb.joint[2].torque_nm = r.support_second_nm + r.balance_second_nm;
    c.flag_info.suspend_flag_L = c.flag_info.suspend_flag_R = ON_GROUND;
    for (unsigned i = 1; i <= 116; ++i)
    {
        c.cycle_ms = fb.now_tick = fb.now_ms = 4 * i;
        for (unsigned k = 0; k < 4; ++k)
        {
            ++fb.joint[k].sequence;
            fb.joint[k].received_ms = fb.now_ms;
        }
        fb.wheel[0].received_tick = fb.wheel[1].received_tick = fb.now_tick;
        chassis_odometry.imu_fresh = i <= 60 || i > 110;
        if (i == 61)
            accel[0] = .6f;
        if (i == 112)
            fb.joint[0].received_ms -= 21;
        if (i == 113)
            fb.wheel[0].received_tick -= 21;
        if (i == 114)
            gyro[1] = NAN;
        if (i == 115)
            gyro[1] = 0;
        if (i == 116)
            fb.joint[1].position_rad = NAN;
        chassis_observer_update(&c, .004f, &fb);
        if (i == 60)
        {
            assert(quiet && accepted == 60);
            assert(fabsf(c.torque_info.radial_error_n[0] - 5.f) < 1e-4f);
            assert(fabsf(c.torque_info.radial_error_n[1] + 3.f) < 1e-4f);
        }
        if (i >= 61 && i <= 110)
            assert(!quiet && !chassis_odometry.fusion_valid && accepted == 60 &&
                   chassis_odometry.sample_valid && !chassis_odometry.speed_m_s);
        if (i == 111 || i == 115)
            assert(chassis_odometry.fusion_valid);
        if (i == 112 || i == 113 || i == 116)
            assert(!chassis_odometry.sample_valid && !chassis_odometry.fusion_valid);
        if (i == 114)
            assert(!chassis_odometry.imu_fresh && !chassis_odometry.fusion_valid);
    }
    assert(accepted == 62 && isfinite(c.chassis_posture_info.chassis_posture_L.leg_length));
    puts("PASS observer: stale or nonfinite feedback, raw wheel fallback, KF readmission");
}
