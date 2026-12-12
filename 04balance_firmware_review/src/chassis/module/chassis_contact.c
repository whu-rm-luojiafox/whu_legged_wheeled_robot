#include "chassis_types.h"
#include "chassis_contact.h"
#include "FreeRTOS.h"
#include "task.h"

#define LOWER_SUPPORT_FORCE 0.0f

/* 轮端质量以 kg 计，重力加速度以 m/s² 计。 */
static const fp32 gravity_m_s2 = 9.81f;
static const fp32 wheel_mass_kg = 0.51f;

static void calculate_wheel_vertical_acceleration(chassis_move_t *chassis)
{
    chassis->chassis_posture_info.chassis_accel =
        chassis->chassis_posture_info.z_accel - gravity_m_s2 * cos(chassis->chassis_posture_info.pitch_angle);

    chassis->chassis_posture_info.foot_accel_L =
        +chassis->chassis_posture_info.chassis_accel -
        chassis->chassis_posture_info.chassis_posture_L.leg_ddlength *
            cos(chassis->chassis_posture_info.chassis_posture_L.leg_angle);

    chassis->chassis_posture_info.foot_accel_R =
        +chassis->chassis_posture_info.chassis_accel -
        chassis->chassis_posture_info.chassis_posture_R.leg_ddlength *
            cos(chassis->chassis_posture_info.chassis_posture_R.leg_angle);
}

/* 每侧支撑力由关节力投影、轮端重力和惯性力合成。 */
static void update_support_forces(chassis_move_t *chassis)
{
    //计算腿部支持力
    chassis->torque_info.forque_L = chassis->torque_info.joint_vertical_torque_L *
                                        cos(chassis->chassis_posture_info.chassis_posture_L.leg_angle) -
                                    chassis->torque_info.joint_horizontal_torque_L *
                                        sin(chassis->chassis_posture_info.chassis_posture_L.leg_angle) /
                                        chassis->chassis_posture_info.chassis_posture_L.leg_length;
    chassis->torque_info.forque_R = chassis->torque_info.joint_vertical_torque_R *
                                        cos(chassis->chassis_posture_info.chassis_posture_R.leg_angle) -
                                    chassis->torque_info.joint_horizontal_torque_R *
                                        sin(chassis->chassis_posture_info.chassis_posture_R.leg_angle) /
                                        chassis->chassis_posture_info.chassis_posture_R.leg_length;
    fp32 temp_L = fp32_constrain(chassis->torque_info.forque_L, -100.0f, 100.0f);
    fp32 temp_R = fp32_constrain(chassis->torque_info.forque_R, -100.0f, 100.0f);
    //计算加速度环节
    calculate_wheel_vertical_acceleration(chassis);
    //支持力计算环节
    chassis->torque_info.supportive_force_L =
        temp_L + wheel_mass_kg * gravity_m_s2 + wheel_mass_kg * chassis->chassis_posture_info.foot_accel_L;
    chassis->torque_info.supportive_force_R =
        temp_R + wheel_mass_kg * gravity_m_s2 + wheel_mass_kg * chassis->chassis_posture_info.foot_accel_R;
    chassis->torque_info.supportive_force_L =
        0.7f * chassis->torque_info.supportive_force_L + 0.3f * chassis->torque_info.last_supportive_force_L;
    chassis->torque_info.supportive_force_R =
        0.7f * chassis->torque_info.supportive_force_R + 0.3f * chassis->torque_info.last_supportive_force_R;
    chassis->torque_info.last_supportive_force_L = chassis->torque_info.supportive_force_L;
    chassis->torque_info.last_supportive_force_R = chassis->torque_info.supportive_force_R;
}

TickType_t offTickL = 0, onTickL = 0;
TickType_t offTickR = 0, onTickR = 0;

/* 两侧共用相同的迟滞区间，计时器独立。阈值之间保持上一次接地状态。 */
static void update_contact_state(float force, TickType_t now, TickType_t *off_tick, TickType_t *on_tick,
                                 suspend_flag_e *state)
{
    if (force <= LOWER_SUPPORT_FORCE)
    {
        if (*off_tick == 0)
            *off_tick = now;
        if (now - *off_tick >= pdMS_TO_TICKS(20))
            *state = OFF_GROUND;
    }
    else
        *off_tick = 0;

    if (force > LOWER_SUPPORT_FORCE + 5.0f)
    {
        if (*on_tick == 0)
            *on_tick = now;
        if (now - *on_tick >= pdMS_TO_TICKS(30))
            *state = ON_GROUND;
    }
    else
        *on_tick = 0;
}

void chassis_contact_update(chassis_move_t *chassis)
{
    chassis->flag_info.last_suspend_flag_L = chassis->flag_info.suspend_flag_L;
    chassis->flag_info.last_suspend_flag_R = chassis->flag_info.suspend_flag_R;
    update_support_forces(chassis);

    TickType_t now = xTaskGetTickCount();
    if (chassis->mode.jumping_stage == EXTENDING_LEGS)
    {
        chassis->flag_info.suspend_flag_L = chassis->flag_info.suspend_flag_R = ON_GROUND;
        offTickL = onTickL = offTickR = onTickR = 0;
    }
    else
    {
        update_contact_state(chassis->torque_info.supportive_force_L, now, &offTickL, &onTickL,
                             &chassis->flag_info.suspend_flag_L);
        update_contact_state(chassis->torque_info.supportive_force_R, now, &offTickR, &onTickR,
                             &chassis->flag_info.suspend_flag_R);
    }
}
