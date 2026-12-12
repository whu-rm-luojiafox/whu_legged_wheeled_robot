#include "chassis_types.h"
#include "chassis_recovery_config.h"
#include "chassis_tuning.h"
#include "chassis_control.h"
#include "chassis_balance.h"
#include "chassis_leg_math.h"
#include "chassis_mode.h"
#include "chassis_observer.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "lqr.h"
#include <math.h>

#define FORWARD_TORQUE (-2.5f)

chassis_feedforward_t chassis_feedforward;
chassis_balance_reference_t chassis_balance_reference;
chassis_lqr_feedback_t chassis_lqr_feedback;

static void calculate_roll(chassis_move_t *c, float dt_s)
{
    pid_type_def *pid = &c->chassis_roll_pid;
    const chassis_posture_info_t *p = &c->chassis_posture_info;
    const uint8_t blending = chassis_recovery_is_active() && chassis_recovery_balance_scale() > 0.0f;
    if ((!chassis_is_balancing_on_ground(c) && !blending) || !isfinite(dt_s) || dt_s <= 0.0f ||
        dt_s > 0.05f || !isfinite(p->roll_angle) || !isfinite(p->roll_angle_set) || !isfinite(p->roll_gyro))
    {
        PID_clear(pid);
        return;
    }
    pid->set = p->roll_angle_set;
    pid->fdb = p->roll_angle;
    pid->error[0] = pid->set - pid->fdb;
    pid->Pout = pid->Kp * pid->error[0];
    pid->Dout = -pid->Kd * p->roll_gyro;
    const float delta_i = pid->Ki * pid->error[0] * dt_s / ROLL_PID_NOMINAL_DT_S;
    const float candidate = fp32_constrain(pid->Iout + delta_i, -pid->max_iout, pid->max_iout);
    const float raw_output = pid->Pout + candidate + pid->Dout;
    const uint8_t actuator_limited = fabsf(c->joint_motor_1.torque_out) >= JOINT_TORQUE_LIMIT - 0.01f ||
                                     fabsf(c->joint_motor_2.torque_out) >= JOINT_TORQUE_LIMIT - 0.01f ||
                                     fabsf(c->joint_motor_3.torque_out) >= JOINT_TORQUE_LIMIT - 0.01f ||
                                     fabsf(c->joint_motor_4.torque_out) >= JOINT_TORQUE_LIMIT - 0.01f;
    /* Allow unwinding, but do not accumulate against the PID output limit. */
    if ((!actuator_limited && fabsf(raw_output) <= pid->max_out) ||
        (actuator_limited ? pid->Iout * delta_i < 0.0f : raw_output * delta_i <= 0.0f))
        pid->Iout = candidate;
    pid->out = fp32_constrain(pid->Pout + pid->Iout + pid->Dout, -pid->max_out, pid->max_out);
}

void chassis_control_init(chassis_move_t *c)
{
    const fp32 leg_L_pid[3] = {LEG_L_SET_PID_KP, LEG_L_SET_PID_KI, LEG_L_SET_PID_KD};
    const fp32 leg_R_pid[3] = {LEG_R_SET_PID_KP, LEG_R_SET_PID_KI, LEG_R_SET_PID_KD};
    const fp32 roll_pid[3] = {ROLL_PID_KP, ROLL_PID_KI, ROLL_PID_KD};
    PID_init(&c->leg_L_length_pid, PID_POSITION, leg_L_pid, LEG_SET_PID_OUT, LEG_L_SET_PID_IOUT);
    PID_init(&c->leg_R_length_pid, PID_POSITION, leg_R_pid, LEG_SET_PID_OUT, LEG_R_SET_PID_IOUT);
    PID_init(&c->chassis_roll_pid, PID_POSITION, roll_pid, ROLL_PID_OUT, ROLL_PID_IOUT);
}

float chassis_control_get_leg_angle_reference(void)
{
    return chassis_balance_reference.leg_ground_rad;
}

static void apply_integral_tuning(pid_type_def *pid, fp32 ki, fp32 limit)
{
    if (!isfinite(ki) || !isfinite(limit) || ki < 0.0f || limit < 0.0f)
        return;
    /* 积分限幅不需要超过整个 PID 的输出限幅。 */
    limit = fminf(limit, pid->max_out);
    pid->Ki = ki;
    pid->max_iout = limit;
    if (pid->Iout > limit)
        pid->Iout = limit;
    else if (pid->Iout < -limit)
        pid->Iout = -limit;
}

static void chassis_apply_roll_pid_tuning(chassis_move_t *chassis)
{
    apply_integral_tuning(&chassis->chassis_roll_pid, tune_roll_ki, tune_roll_i_limit);
}

static void chassis_calculate_lqr_feedback(const chassis_move_t *chassis, const float gain[4][10])
{
    const chassis_posture_info_t *posture = &chassis->chassis_posture_info;
    const chassis_leg_posture_t *left = &posture->chassis_posture_L;
    const chassis_leg_posture_t *right = &posture->chassis_posture_R;
    /* 数组下标与 K 的列一一对应；全部采用“目标 - 测量”。 */
    const float state_error[CHASSIS_LQR_STATE_COUNT] = {
        [LQR_X_POSITION] =
            chassis_odometry.sample_valid ? posture->foot_distance_set - posture->foot_distance_K : 0.0f,
        [LQR_X_SPEED] =
            chassis_odometry.sample_valid ? posture->foot_speed_set - posture->foot_speed_KF : 0.0f,
        [LQR_X_YAW] = posture->yaw_angle_sett - posture->yaw_angle_total,
        [LQR_X_YAW_RATE] = posture->yaw_gyro_set - posture->yaw_gyro,
        [LQR_X_LEG_L_ANGLE] =
            left->leg_angle_set + chassis_balance_reference.leg_ground_rad - left->leg_angle,
        [LQR_X_LEG_L_RATE] = -left->leg_gyro,
        [LQR_X_LEG_R_ANGLE] =
            right->leg_angle_set + chassis_balance_reference.leg_ground_rad - right->leg_angle,
        [LQR_X_LEG_R_RATE] = -right->leg_gyro,
        [LQR_X_BODY_PITCH] =
            posture->pitch_angle_set + chassis_balance_reference.pitch_rad - posture->pitch_angle,
        [LQR_X_BODY_PITCH_RATE] = posture->pitch_gyro_set - posture->pitch_gyro};
    const uint8_t blending = chassis_recovery_is_active() && chassis_recovery_balance_scale() > 0.0f;
    chassis_lqr_feedback_calculate(
        gain, state_error,
        (chassis_is_balancing_on_ground(chassis) || blending) ? tune_lqr_cross_leg_scale : 0.0f,
        &chassis_lqr_feedback);
}

static void chassis_apply_com_feedforward(chassis_move_t *chassis, float dt_s)
{
    chassis_feedforward_step(&chassis_feedforward, chassis_is_balancing_on_ground(chassis),
                             tune_com_ff_enable == 1u, tune_com_ff_moment,
                             chassis->chassis_posture_info.pitch_angle, dt_s);
    /* 模型坐标下左右同号，右腿镜像仍只在 VMC 内进行一次。
     * 不向轮端加恒定驱动力，不绕过原有关节输出限幅。 */
    chassis->torque_info.joint_balancing_torque_L += chassis_feedforward.applied_per_leg_nm;
    chassis->torque_info.joint_balancing_torque_R += chassis_feedforward.applied_per_leg_nm;
}

static void apply_airborne_torque(chassis_move_t *chassis)
{
    // 处理 joint_balancing_torque（平衡力矩）
    if (chassis->flag_info.suspend_flag_R == OFF_GROUND)
    {
        chassis->torque_info.joint_balancing_torque_R =
            (+LQR[LQR_U_LEG_R][LQR_X_LEG_R_ANGLE] *
                 (chassis->chassis_posture_info.chassis_posture_R.leg_angle_set -
                  chassis->chassis_posture_info.chassis_posture_R.leg_angle) +
             LQR[LQR_U_LEG_R][LQR_X_LEG_R_RATE] *
                 (0.0f - chassis->chassis_posture_info.chassis_posture_R.leg_gyro));
        chassis->torque_info.joint_moving_torque_R = 0.0f;
    }

    if (chassis->flag_info.suspend_flag_L == OFF_GROUND)
    {
        chassis->torque_info.joint_balancing_torque_L =
            (+LQR[LQR_U_LEG_L][LQR_X_LEG_L_ANGLE] *
                 (chassis->chassis_posture_info.chassis_posture_L.leg_angle_set -
                  chassis->chassis_posture_info.chassis_posture_L.leg_angle) +
             LQR[LQR_U_LEG_L][LQR_X_LEG_L_RATE] *
                 (0.0f - chassis->chassis_posture_info.chassis_posture_L.leg_gyro));
        chassis->torque_info.joint_moving_torque_L = 0.0f;
    }

    // 处理 foot 相关力矩
    if (chassis->flag_info.suspend_flag_R == OFF_GROUND)
    {
        chassis->torque_info.foot_balancing_torque_R = 0.0f;
        chassis->torque_info.foot_moving_torque_R = 0;
    }

    if (chassis->flag_info.suspend_flag_L == OFF_GROUND)
    {
        chassis->torque_info.foot_balancing_torque_L = 0.0f;
        chassis->torque_info.foot_moving_torque_L = 0;
    }
}

/* 伸腿、收腿阶段使用各自的 PD 参数，常规支撑由腿长 PID 和前馈合成。 */
static void calculate_leg_support(chassis_move_t *chassis)
{
    const chassis_leg_posture_t *left = &chassis->chassis_posture_info.chassis_posture_L;
    const chassis_leg_posture_t *right = &chassis->chassis_posture_info.chassis_posture_R;
    if (chassis->mode.jumping_stage == EXTENDING_LEGS)
    {
        chassis->torque_info.joint_stand_torque_L =
            +jump_stand_PD_L[0] * (left->leg_length_set - left->leg_length) +
            jump_stand_PD_L[1] * (0 - left->leg_dlength_jacobian);

        chassis->torque_info.joint_stand_torque_R =
            +jump_stand_PD_R[0] * (right->leg_length_set - right->leg_length) +
            jump_stand_PD_R[1] * (0 - right->leg_dlength_jacobian);
    }
    else if (chassis->mode.jumping_stage == CONSTACTING_LEGS_2)
    {
        chassis->torque_info.joint_stand_torque_L =
            +jump_canstacting_PD_L[0] * (left->leg_length_set - left->leg_length) +
            jump_canstacting_PD_L[1] * (0 - left->leg_dlength_jacobian);

        chassis->torque_info.joint_stand_torque_R =
            +jump_canstacting_PD_R[0] * (right->leg_length_set - right->leg_length) +
            jump_canstacting_PD_R[1] * (0 - right->leg_dlength_jacobian);
    }
    else
    {
        PID_calc(&chassis->leg_L_length_pid, left->leg_length, left->leg_length_set);
        PID_calc(&chassis->leg_R_length_pid, right->leg_length, right->leg_length_set);
        chassis->torque_info.joint_stand_torque_L =
            chassis->leg_L_length_pid.out +
            (chassis->flag_info.suspend_flag_L == OFF_GROUND ? 0.6f * FEED_f : FEED_f);
        chassis->torque_info.joint_stand_torque_R =
            chassis->leg_R_length_pid.out +
            (chassis->flag_info.suspend_flag_R == OFF_GROUND ? 0.6f * FEED_f : FEED_f);
    }
}

static void apply_leg_feedback(chassis_move_t *chassis)
{
    const chassis_leg_posture_t *left = &chassis->chassis_posture_info.chassis_posture_L;
    const chassis_leg_posture_t *right = &chassis->chassis_posture_info.chassis_posture_R;
    if (chassis->mode.jumping_stage == CONSTACTING_LEGS_2)
    {
        /* 空中收腿阶段只保留各腿自身的角度和角速度反馈。 */
        chassis->torque_info.joint_balancing_torque_L =
            (+LQR[LQR_U_LEG_L][LQR_X_LEG_L_ANGLE] * (left->leg_angle_set - left->leg_angle) +
             LQR[LQR_U_LEG_L][LQR_X_LEG_L_RATE] * (0.0f - left->leg_gyro));
        chassis->torque_info.joint_balancing_torque_R =
            (+LQR[LQR_U_LEG_R][LQR_X_LEG_R_ANGLE] * (right->leg_angle_set - right->leg_angle) +
             LQR[LQR_U_LEG_R][LQR_X_LEG_R_RATE] * (0.0f - right->leg_gyro));

        chassis->torque_info.joint_moving_torque_L = 0.0f;
        chassis->torque_info.joint_moving_torque_R = 0.0f;
    }
    else
    {
        /* 虚拟腿摆动力矩：后续再与腿长支撑力一起经 VMC 分配到关节电机。 */
        chassis->torque_info.joint_balancing_torque_L = chassis_lqr_feedback.left_leg.balance_nm;
        chassis->torque_info.joint_balancing_torque_R = chassis_lqr_feedback.right_leg.balance_nm;
        chassis->torque_info.joint_moving_torque_L = chassis_lqr_feedback.left_leg.motion_nm;
        chassis->torque_info.joint_moving_torque_R = chassis_lqr_feedback.right_leg.motion_nm;
    }
}

static void apply_wheel_feedback_and_limits(chassis_move_t *chassis)
{
    /* 轮端力矩：LQR 输出为模型坐标，在这里保留原有右轮镜像。 */
    chassis->torque_info.foot_balancing_torque_L = chassis_lqr_feedback.left_wheel.balance_nm;
    chassis->torque_info.foot_moving_torque_L = chassis_lqr_feedback.left_wheel.motion_nm;
    chassis->torque_info.foot_balancing_torque_R = -chassis_lqr_feedback.right_wheel.balance_nm;
    chassis->torque_info.foot_moving_torque_R = -chassis_lqr_feedback.right_wheel.motion_nm;

    if (chassis->flag_info.suspend_flag_R == OFF_GROUND || chassis->flag_info.suspend_flag_L == OFF_GROUND)
    {
        // 离地状态统一处理
        apply_airborne_torque(chassis);
    }
    chassis->torque_info.foot_moving_torque_L =
        fp32_constrain(chassis->torque_info.foot_moving_torque_L, -MAX_ACCL, MAX_ACCL);
    chassis->torque_info.foot_moving_torque_R =
        fp32_constrain(chassis->torque_info.foot_moving_torque_R, -MAX_ACCL, MAX_ACCL);
    chassis->torque_info.joint_moving_torque_L =
        fp32_constrain(chassis->torque_info.joint_moving_torque_L, -MAX_ACCL_JOINT, MAX_ACCL_JOINT);
    chassis->torque_info.joint_moving_torque_R =
        fp32_constrain(chassis->torque_info.joint_moving_torque_R, -MAX_ACCL_JOINT, MAX_ACCL_JOINT);
}

void chassis_control_calculate(chassis_move_t *chassis, float dt_s)
{
    chassis_leg_posture_t *left = &chassis->chassis_posture_info.chassis_posture_L;
    chassis_leg_posture_t *right = &chassis->chassis_posture_info.chassis_posture_R;
    chassis->swing_velocity_active = 0u;
    chassis->swing_rate_L = chassis->swing_rate_R = 0.0f;
    chassis_apply_roll_pid_tuning(chassis);
    const float leg_length_m = 0.5f * (left->leg_length + right->leg_length);
    chassis_balance_reference_step(&chassis_balance_reference, chassis->mode.chassis_mode == ENABLE_CHASSIS,
                                   tune_balance_pitch_rad, leg_length_m, tune_balance_leg_ground_rad, dt_s);

    chassis_lqr_gain_calculate(left->leg_length, right->leg_length, LQR);
    /* 预起立阶段由恢复控制器输出速度/PID，先不计算大角度 LQR 力矩。 */
    if (chassis->mode.chassis_balancing_mode == FOOT_LAUNCHING ||
        (chassis_recovery_is_active() && chassis_recovery_balance_scale() == 0.0f))
    {
        PID_clear(&chassis->chassis_roll_pid);
        chassis_lqr_feedback = (chassis_lqr_feedback_t){0};
        return;
    }
    calculate_roll(chassis, dt_s);
    chassis->torque_info.joint_roll_torque_R = -chassis->chassis_roll_pid.out;
    chassis->torque_info.joint_roll_torque_L = chassis->chassis_roll_pid.out;

    calculate_leg_support(chassis);
    chassis_calculate_lqr_feedback(chassis, LQR);
    apply_leg_feedback(chassis);
    apply_wheel_feedback_and_limits(chassis);
    chassis_apply_com_feedforward(chassis, dt_s);
}

/* 起立力矩先按每台电机限幅，再限制变化率；正常运动保留原限幅。 */
static uint8_t startup_torque_ramp;

static float limit_joint_torque(float request, float previous, float dt_s)
{
    const float limit = chassis_recovery_joint_torque_limit();
    request = fp32_constrain(request, -limit, limit);
    if ((!chassis_recovery_is_active() && !startup_torque_ramp) || limit == 0.0f)
        return request;
    const float step = STARTUP_JOINT_TORQUE_SLEW_NM_S * dt_s;
    previous = isfinite(previous) ? fp32_constrain(previous, -limit, limit) : 0.0f;
    return previous + fp32_constrain(request - previous, -step, step);
}

/* 调试波形沿用原有字段名。左右两侧的 first/second 分别对应电机 1/2 与 4/3，
 * 各分量记录限幅前的电机侧力矩，单位 N·m。 */
static void record_joint_torque_components(torque_info_t *record, const chassis_leg_motor_torque_t *left,
                                           const chassis_leg_motor_torque_t *right)
{
    record->joint_vertical_torque_temp1_L = left->support_first_nm;
    record->joint_vertical_torque_temp2_L = left->support_second_nm;
    record->joint_horizontal_torque_temp1_L = left->balance_first_nm;
    record->joint_horizontal_torque_temp2_L = left->balance_second_nm;
    record->joint_vertical_torque_temp1_R = right->support_first_nm;
    record->joint_vertical_torque_temp2_R = right->support_second_nm;
    record->joint_horizontal_torque_temp1_R = right->balance_first_nm;
    record->joint_horizontal_torque_temp2_R = right->balance_second_nm;
}

/* 从速度模式切回时，用实测承载力矩作为斜率限制的起点。 */
static float previous_joint_torque(const joint_motor_t *motor)
{
    return motor->velocity_native ? motor->torque_get : motor->torque_out;
}

static void compose_wheel_and_leg_torques(chassis_move_t *chassis, uint8_t climb_length_only)
{
    chassis->torque_info.foot_horizontal_torque_L =
        chassis->torque_info.foot_balancing_torque_L + chassis->torque_info.foot_moving_torque_L;
    chassis->torque_info.foot_horizontal_torque_R =
        chassis->torque_info.foot_balancing_torque_R +
        chassis->torque_info.foot_moving_torque_R; // 足端轮子水平力矩

    chassis->foot_motor_L.torque_out = chassis->torque_info.foot_horizontal_torque_L;
    chassis->foot_motor_R.torque_out = chassis->torque_info.foot_horizontal_torque_R;
    chassis->foot_motor_L.torque_out =
        fp32_constrain(chassis->foot_motor_L.torque_out, -MAX_FOOT_OUTPUT, MAX_FOOT_OUTPUT);
    chassis->foot_motor_R.torque_out =
        fp32_constrain(chassis->foot_motor_R.torque_out, -MAX_FOOT_OUTPUT, MAX_FOOT_OUTPUT);
    /* 只控腿长时同步切掉固定前馈，防止再次引入摆腿力矩。 */
    const fp32 forward_torque =
        climb_length_only || chassis->swing_velocity_active || chassis->mode.chassis_mode != ENABLE_CHASSIS
            ? 0.0f
            : FORWARD_TORQUE * chassis_recovery_balance_scale();
    chassis->torque_info.joint_horizontal_torque_L = chassis->torque_info.joint_balancing_torque_L +
                                                     chassis->torque_info.joint_moving_torque_L +
                                                     forward_torque;
    chassis->torque_info.joint_horizontal_torque_R = chassis->torque_info.joint_balancing_torque_R +
                                                     chassis->torque_info.joint_moving_torque_R +
                                                     forward_torque;

    chassis->torque_info.joint_vertical_torque_L =
        chassis->torque_info.joint_stand_torque_L + chassis->torque_info.joint_roll_torque_L;
    chassis->torque_info.joint_vertical_torque_R =
        chassis->torque_info.joint_stand_torque_R + chassis->torque_info.joint_roll_torque_R;
}

void chassis_control_map(chassis_move_t *chassis, float dt_s)
{
    if (chassis_recovery_is_active())
        startup_torque_ramp = 1u;
    const float previous_torque_1 = previous_joint_torque(&chassis->joint_motor_1);
    const float previous_torque_2 = previous_joint_torque(&chassis->joint_motor_2);
    const float previous_torque_3 = previous_joint_torque(&chassis->joint_motor_3);
    const float previous_torque_4 = previous_joint_torque(&chassis->joint_motor_4);
    /* 所有目标和恢复力矩已更新；本周期只映射一次。
     * 进入 PULL_UP 时同周期清掉非腿长方向的输出。 */
    const uint8_t climb_length_only = chassis_climb_is_length_only();
    const uint8_t speed_control =
        chassis->swing_velocity_active && !climb_length_only && chassis->mode.chassis_mode == ENABLE_CHASSIS;
    /* 同一侧两台电机共用速度设定，右侧镜像取反。 */
    chassis->joint_motor_1.velocity_set = chassis->joint_motor_2.velocity_set =
        speed_control ? chassis->swing_rate_L : 0.0f;
    chassis->joint_motor_3.velocity_set = chassis->joint_motor_4.velocity_set =
        speed_control ? -chassis->swing_rate_R : 0.0f;
    chassis->joint_motor_1.velocity_native = chassis->joint_motor_2.velocity_native =
        chassis->joint_motor_3.velocity_native = chassis->joint_motor_4.velocity_native = speed_control;
    /* 失能时清零实际命令，避免再次使能时从未下发的力矩开始限斜率。 */
    /* 同步时旧反馈可能来自速度环，不能用它作收腿力矩斜坡起点。 */
    if (speed_control || chassis->mode.chassis_mode == DISABLE_CHASSIS ||
        chassis_recovery_stage() == REC_SYNC || chassis_recovery_stage() == REC_WAIT)
    {
        chassis->joint_motor_1.torque_out = chassis->joint_motor_2.torque_out =
            chassis->joint_motor_3.torque_out = chassis->joint_motor_4.torque_out = 0.0f;
        chassis->foot_motor_L.torque_out = chassis->foot_motor_R.torque_out = 0.0f;
        return;
    }
    if (climb_length_only)
    {
        torque_info_t *torque = &chassis->torque_info;
        torque->joint_stand_torque_L = chassis->leg_L_length_pid.out;
        torque->joint_stand_torque_R = chassis->leg_R_length_pid.out;
        torque->foot_balancing_torque_L = torque->foot_balancing_torque_R = 0.0f;
        torque->foot_moving_torque_L = torque->foot_moving_torque_R = 0.0f;
        torque->joint_balancing_torque_L = torque->joint_balancing_torque_R = 0.0f;
        torque->joint_moving_torque_L = torque->joint_moving_torque_R = 0.0f;
        torque->joint_roll_torque_L = torque->joint_roll_torque_R = 0.0f;

        chassis_lqr_feedback = (chassis_lqr_feedback_t){0};
        chassis_feedforward.target_per_leg_nm = 0.0f;
        chassis_feedforward.applied_per_leg_nm = 0.0f;
    }

    /* N=d(phi1,phi2)/d(length,Q0) 是逆运动学雅可比。
     * phi1=-q_first, phi2=q_second，故电机力矩为
     * diag(-1,+1)*N^(-T)*[F,T_local]，不能遗漏电机坐标变换。
     * 左腿电机顺序为 (1,2)，theta_L=Q0；右腿为 (4,3)，theta_R=-Q0。
     * 因此 T_local_L=T_model_L，T_local_R=-T_model_R。
     */
    const chassis_leg_jacobian_t left_jacobian =
        chassis_leg_inverse_jacobian(&chassis->chassis_posture_info.chassis_posture_L);
    const chassis_leg_jacobian_t right_jacobian =
        chassis_leg_inverse_jacobian(&chassis->chassis_posture_info.chassis_posture_R);
    chassis->mapping_info.invJ1_L = left_jacobian.n11;
    chassis->mapping_info.invJ2_L = left_jacobian.n21;
    chassis->mapping_info.invJ3_L = left_jacobian.n12;
    chassis->mapping_info.invJ4_L = left_jacobian.n22;
    chassis->mapping_info.invJ1_R = right_jacobian.n11;
    chassis->mapping_info.invJ2_R = right_jacobian.n21;
    chassis->mapping_info.invJ3_R = right_jacobian.n12;
    chassis->mapping_info.invJ4_R = right_jacobian.n22;

    compose_wheel_and_leg_torques(chassis, climb_length_only);
    const chassis_leg_motor_torque_t left_torque =
        chassis_leg_map_wrench(left_jacobian, chassis->torque_info.joint_vertical_torque_L,
                               chassis->torque_info.joint_horizontal_torque_L, 0);
    const chassis_leg_motor_torque_t right_torque =
        chassis_leg_map_wrench(right_jacobian, chassis->torque_info.joint_vertical_torque_R,
                               chassis->torque_info.joint_horizontal_torque_R, 1);
    record_joint_torque_components(&chassis->torque_info, &left_torque, &right_torque);

    chassis->joint_motor_1.torque_out = left_torque.support_first_nm + left_torque.balance_first_nm;
    chassis->joint_motor_2.torque_out = left_torque.support_second_nm + left_torque.balance_second_nm;
    chassis->joint_motor_4.torque_out = right_torque.support_first_nm + right_torque.balance_first_nm;
    chassis->joint_motor_3.torque_out = right_torque.support_second_nm + right_torque.balance_second_nm;

    /* PID 缩腿时为较低限幅；LQR 接管时逐步恢复到正常力矩范围。 */
    chassis->joint_motor_1.torque_out =
        limit_joint_torque(chassis->joint_motor_1.torque_out, previous_torque_1, dt_s);
    chassis->joint_motor_2.torque_out =
        limit_joint_torque(chassis->joint_motor_2.torque_out, previous_torque_2, dt_s);
    chassis->joint_motor_3.torque_out =
        limit_joint_torque(chassis->joint_motor_3.torque_out, previous_torque_3, dt_s);
    chassis->joint_motor_4.torque_out =
        limit_joint_torque(chassis->joint_motor_4.torque_out, previous_torque_4, dt_s);

    /* LQR 交接时间结束后，若发送力矩还没追上请求，继续平滑到追上为止。
     * 避免取消变化率限制的那一拍再出现一个力矩阶跃。 */
    if (!chassis_recovery_is_active() &&
        fabsf(chassis->joint_motor_1.torque_out -
              fp32_constrain(left_torque.support_first_nm + left_torque.balance_first_nm, -JOINT_TORQUE_LIMIT,
                             JOINT_TORQUE_LIMIT)) < 0.0001f &&
        fabsf(chassis->joint_motor_2.torque_out -
              fp32_constrain(left_torque.support_second_nm + left_torque.balance_second_nm,
                             -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT)) < 0.0001f &&
        fabsf(chassis->joint_motor_3.torque_out -
              fp32_constrain(right_torque.support_second_nm + right_torque.balance_second_nm,
                             -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT)) < 0.0001f &&
        fabsf(chassis->joint_motor_4.torque_out -
              fp32_constrain(right_torque.support_first_nm + right_torque.balance_first_nm,
                             -JOINT_TORQUE_LIMIT, JOINT_TORQUE_LIMIT)) < 0.0001f)
        startup_torque_ramp = 0u;
}
