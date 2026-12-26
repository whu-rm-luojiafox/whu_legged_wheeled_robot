#include "chassis_types.h"
#include "chassis_observer.h"
#include "chassis_contact.h"
#include "chassis_mode.h"
#include "kalman_service.h"
#include "ins_axes.h"
#include <math.h>

chassis_odometry_t chassis_odometry;
static chassis_contact_t contact_timers;

chassis_joint_status_t chassis_joint_status;
static void read_motor_feedback(chassis_move_t *chassis, const motor_feedback_t *feedback)
{
    joint_motor_t *joints[4] = {&chassis->joint_motor_1, &chassis->joint_motor_2, &chassis->joint_motor_3,
                                &chassis->joint_motor_4};
    const joint_feedback_t *sample = feedback->joint;
    chassis_joint_status.fresh_mask = 0u;
    for (unsigned i = 0; i < 4; ++i)
    {
        chassis_joint_status.sequence[i] = sample[i].sequence;
        chassis_joint_status.state[i] = sample[i].state;
        chassis_joint_status.age_ms[i] = feedback->now_ms - sample[i].received_ms;
        if (chassis_joint_status.sequence[i] && chassis_joint_status.age_ms[i] <= CHASSIS_JOINT_FRESH_MS &&
            isfinite(sample[i].position_rad) && isfinite(sample[i].velocity_rad_s) && isfinite(sample[i].torque_nm))
        {
            joints[i]->position = sample[i].position_rad;
            joints[i]->velocity = sample[i].velocity_rad_s;
            joints[i]->torque_get = sample[i].torque_nm;
            chassis_joint_status.fresh_mask |= 1u << i;
        }
    }
    chassis->foot_motor_L.speed = -feedback->wheel[0].speed_rpm * 2 * PI / 60 /
                                  CHASSIS_WHEEL_REDUCTION * CHASSIS_WHEEL_RADIUS_M; // rpm -> m/s
    chassis->foot_motor_R.speed = feedback->wheel[1].speed_rpm * 2 * PI / 60 /
                                  CHASSIS_WHEEL_REDUCTION * CHASSIS_WHEEL_RADIUS_M;
    chassis->chassis_posture_info.foot_speed =
        (chassis->foot_motor_L.speed + chassis->foot_motor_R.speed) / 2.0f;

    /* 缺一路就保留上一组几何。上一拍的控制映射仅用于独立核对径向力。 */
    torque_info_t *t = &chassis->torque_info;
    t->radial_error_n[0] = t->radial_error_n[1] = NAN;
    if (chassis_joint_status.fresh_mask != 0x0fu)
        return;
    const mapping_info_t *n = &chassis->mapping_info;
    /* 由 tau = diag(-1,1) N^(-T) [F,T] 反算 F，左腿电机 1/2，右腿 4/3。 */
    if (fabsf(n->invJ1_L * n->invJ4_L - n->invJ2_L * n->invJ3_L) > 1e-6f)
        t->radial_error_n[0] = -n->invJ1_L * joints[0]->torque_get + n->invJ2_L * joints[1]->torque_get -
                               t->joint_vertical_torque_L;
    if (fabsf(n->invJ1_R * n->invJ4_R - n->invJ2_R * n->invJ3_R) > 1e-6f)
        t->radial_error_n[1] = -n->invJ1_R * joints[3]->torque_get + n->invJ2_R * joints[2]->torque_get -
                               t->joint_vertical_torque_R;

    //足端角度解算
    chassis_leg_forward_kinematics(&chassis->chassis_posture_info.chassis_posture_L,
                                   chassis->joint_motor_1.position, chassis->joint_motor_1.velocity,
                                   chassis->joint_motor_2.position, chassis->joint_motor_2.velocity);
    chassis_leg_forward_kinematics(&chassis->chassis_posture_info.chassis_posture_R,
                                   chassis->joint_motor_4.position, chassis->joint_motor_4.velocity,
                                   chassis->joint_motor_3.position, chassis->joint_motor_3.velocity);
}

static void read_imu_feedback(chassis_move_t *chassis)
{
    for (unsigned axis = 0; axis < 3; ++axis)
        if (!isfinite(chassis->chassis_INS_angle[axis]) || !isfinite(chassis->chassis_INS_gyro[axis]) ||
            !isfinite(chassis->chassis_INS_accel[axis]))
        {
            chassis_odometry.imu_fresh = 0u;
            return;
        }
    //陀螺仪数据更新
    chassis->chassis_posture_info.yaw_gyro = chassis->chassis_INS_gyro[INS_GYRO_YAW_ADDRESS_OFFSET];
    chassis->chassis_posture_info.pitch_gyro = chassis->chassis_INS_gyro[INS_GYRO_PITCH_ADDRESS_OFFSET];
    chassis->chassis_posture_info.roll_gyro = chassis->chassis_INS_gyro[INS_GYRO_ROLL_ADDRESS_OFFSET];

    chassis->chassis_posture_info.x_accel = chassis->chassis_INS_accel[INS_ACCEL_X_ADDRESS_OFFSET];
    chassis->chassis_posture_info.y_accel = chassis->chassis_INS_accel[INS_ACCEL_Y_ADDRESS_OFFSET];
    chassis->chassis_posture_info.z_accel = chassis->chassis_INS_accel[INS_ACCEL_Z_ADDRESS_OFFSET];

    chassis->chassis_posture_info.yaw_angle = rad_format(chassis->chassis_INS_angle[INS_YAW_ADDRESS_OFFSET]);
    const float yaw_delta =
        chassis->chassis_posture_info.yaw_angle - chassis->chassis_posture_info.yaw_angle_last;
    if (yaw_delta < -PI)
    {
        chassis->chassis_posture_info.yaw_round_cnt++;
    }
    else if (yaw_delta > PI)
    {
        chassis->chassis_posture_info.yaw_round_cnt--;
    }
    chassis->chassis_posture_info.yaw_angle_total =
        chassis->chassis_posture_info.yaw_round_cnt * PI2 + chassis->chassis_posture_info.yaw_angle;
    chassis->chassis_posture_info.yaw_angle_last = chassis->chassis_posture_info.yaw_angle;
    chassis->chassis_posture_info.pitch_angle =
        rad_format(chassis->chassis_INS_angle[INS_PITCH_ADDRESS_OFFSET]);
    chassis->chassis_posture_info.roll_angle = chassis->chassis_INS_angle[INS_ROLL_ADDRESS_OFFSET];
}

/* 两侧局部坐标镜像，发布时统一为对地腿角及角速度。 */
static void update_ground_angles(chassis_posture_info_t *posture)
{
    posture->chassis_posture_L.leg_angle = posture->chassis_posture_L.leg_angle_local + posture->pitch_angle;
    posture->chassis_posture_R.leg_angle = -posture->chassis_posture_R.leg_angle_local + posture->pitch_angle;
    posture->chassis_posture_L.leg_gyro = posture->chassis_posture_L.leg_gyro_local + posture->pitch_gyro;
    posture->chassis_posture_R.leg_gyro = -posture->chassis_posture_R.leg_gyro_local + posture->pitch_gyro;
}

/* 首帧及异常周期只建立差分基准。dt_s 包含本轮任务调度和通信耗时。 */
static void update_leg_history(chassis_leg_posture_t *leg, float dt_s, uint8_t reset)
{
    const float alpha = 0.7f;
    if (reset)
    {
        leg->leg_ddlength = 0.0f;
    }
    else
    {
        const float acceleration = (leg->leg_dlength_jacobian - leg->last_leg_dlength_jacobian) / dt_s;
        leg->leg_ddlength = alpha * acceleration + (1.0f - alpha) * leg->last_leg_ddlength;
    }
    leg->last_leg_angle = leg->leg_angle;
    leg->last_leg_length = leg->leg_length;
    leg->last_leg_dlength_jacobian = leg->leg_dlength_jacobian;
    leg->last_leg_ddlength = leg->leg_ddlength;
}

static void read_feedback(chassis_move_t *chassis, float dt_s, const motor_feedback_t *feedback)
{
    const uint8_t previous_mask = chassis_joint_status.fresh_mask;
    read_motor_feedback(chassis, feedback);
    read_imu_feedback(chassis);
    chassis_posture_info_t *posture = &chassis->chassis_posture_info;
    update_ground_angles(posture);
    const uint8_t reset = chassis->flag_info.init_flag || previous_mask != 0x0fu ||
                          chassis_joint_status.fresh_mask != 0x0fu ||
                          !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f;
    update_leg_history(&posture->chassis_posture_L, dt_s, reset);
    update_leg_history(&posture->chassis_posture_R, dt_s, reset);
    //云台相对角度更新
    if (isfinite(feedback->yaw_deg))
        chassis->gimbal_yaw_motor.relative_angle = theta_format(feedback->yaw_deg);
}

/* ZYX 姿态，车体系 X前/Y左/Z上；水平投影中重力分量为零。 */
static float forward_acceleration(float ax, float ay, float az, float pitch, float roll)
{
    return cosf(pitch) * ax + sinf(pitch) * (sinf(roll) * ay + cosf(roll) * az);
}
float wheel_velocity;
static void update_velocity(chassis_move_t *chassis, float dt_s, const motor_feedback_t *feedback)
{
    /* 本周期 IMU、腿部和接地检测已更新，统一在这里发布速度和里程。 */
    const uint32_t timeout = CHASSIS_SENSOR_FRESH_MS;
    const uint32_t tick_l = feedback->wheel[0].received_tick;
    const uint32_t tick_r = feedback->wheel[1].received_tick;
    const uint32_t tick_yaw = feedback->yaw_tick;
    const uint32_t now = feedback->now_tick;
    chassis_odometry.yaw_fresh = tick_yaw != 0u && now - tick_yaw <= timeout && isfinite(feedback->yaw_deg);
    chassis_odometry.wheels_fresh =
        tick_l != 0u && tick_r != 0u && now - tick_l <= timeout && now - tick_r <= timeout &&
        isfinite(chassis->foot_motor_L.speed) && isfinite(chassis->foot_motor_R.speed);
    const uint8_t wheel_valid = chassis_odometry.wheels_fresh && chassis_joint_status.fresh_mask == 0x0fu &&
                                chassis->flag_info.suspend_flag_L == ON_GROUND &&
                                chassis->flag_info.suspend_flag_R == ON_GROUND;
    wheel_velocity = 0.5f * chassis->foot_motor_L.speed + 0.5f * chassis->foot_motor_R.speed;
    const chassis_posture_info_t *posture = &chassis->chassis_posture_info;
    const float acceleration = chassis_odometry.imu_fresh
        ? forward_acceleration(posture->x_accel, posture->y_accel, posture->z_accel,
                               posture->pitch_angle, posture->roll_angle)
        : NAN;
    const chassis_command_t *cmd = &chassis->command;
    chassis_odometry.forward_accel_m_s2 = acceleration;
    const uint8_t quiet =
        wheel_valid && chassis_odometry.imu_fresh &&
        chassis_is_balancing_on_ground(&chassis->mode, &chassis->flag_info, &chassis->command) &&
        isfinite(dt_s) && dt_s > 0.0f && dt_s <= 0.05f && fabsf(cmd->vx_set) < 0.02f &&
        fabsf(cmd->vy_set) < 0.02f && fabsf(cmd->wz_set) < 0.02f && fabsf(posture->yaw_gyro_set) < 0.02f &&
        fabsf(posture->yaw_gyro) < 0.08f && fabsf(wheel_velocity) < 0.04f &&
        fabsf(chassis->foot_motor_L.speed) < 0.05f && fabsf(chassis->foot_motor_R.speed) < 0.05f &&
        fabsf(posture->pitch_gyro) < 0.08f && fabsf(posture->roll_gyro) < 0.08f &&
        fabsf(posture->chassis_posture_L.leg_gyro) < 0.08f &&
        fabsf(posture->chassis_posture_R.leg_gyro) < 0.08f &&
        fabsf(acceleration - chassis_velocity_kf_get()->accel_bias_m_s2) < 0.15f;
    chassis_odometry.stationary_time_s =
        quiet ? fminf(chassis_odometry.stationary_time_s + dt_s, 0.2f) : 0.0f;
    chassis_odometry.stationary_filter = chassis_odometry.stationary_time_s >= 0.2f;
    chassis_velocity_kf_set_stationary(chassis_odometry.stationary_filter);
    const uint8_t fused_valid = chassis_velocity_kf_update(acceleration, wheel_velocity, dt_s,
                                                           wheel_valid && chassis_odometry.imu_fresh);
    const chassis_velocity_kf_result_t *result = chassis_velocity_kf_get();

    /* IMU/滤波异常但落地轮速仍可信时，回退原轮速。
     * 两者都无效则暂停积分和位置锁，不能继续使用过期的 KF 数值。 */
    const float speed = fused_valid ? result->speed_m_s : (wheel_valid ? wheel_velocity : NAN);
    chassis_odometry.accel_bias_m_s2 = result->accel_bias_m_s2;
    chassis_odometry.fusion_valid = result->valid;
    chassis_odometry.left_current = feedback->wheel[0].current_raw;
    chassis_odometry.right_current = feedback->wheel[1].current_raw;
    chassis_odometry.sample_valid = isfinite(speed) && isfinite(dt_s) && dt_s > 0.0f && dt_s <= 0.05f;
    chassis_odometry.speed_m_s = chassis_odometry.sample_valid ? speed : 0.0f;
    if (chassis_odometry.sample_valid)
        chassis_odometry.distance_m += speed * dt_s;
    chassis->chassis_posture_info.speed_m_s = chassis_odometry.speed_m_s;
    chassis->chassis_posture_info.distance_m = chassis_odometry.distance_m;
}

void chassis_observer_init(chassis_move_t *c, const motor_feedback_t *feedback)
{
    chassis_velocity_kf_init(0.0f);
    chassis_odometry = (chassis_odometry_t){0};
    chassis_joint_status = (chassis_joint_status_t){0};
    contact_timers = (chassis_contact_t){0};
    c->flag_info.init_flag = 1;
    read_feedback(c, 0.0f, feedback);
    c->flag_info.init_flag = 0;
    c->gimbal_yaw_motor.relative_angle_init = CHASSIS_GIMBAL_FORWARD_DEG;
}

void chassis_observer_update(chassis_move_t *c, float dt_s, const motor_feedback_t *feedback)
{
    read_feedback(c, dt_s, feedback);
    if (chassis_odometry.imu_fresh && chassis_joint_status.fresh_mask == 0x0fu)
        chassis_contact_update(&contact_timers, &c->chassis_posture_info, &c->torque_info, &c->flag_info,
                               c->mode.jumping_stage, c->cycle_ms);
    else
        contact_timers = (chassis_contact_t){0};
    update_velocity(c, dt_s, feedback);
}
