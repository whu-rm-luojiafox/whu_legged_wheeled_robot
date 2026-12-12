#ifndef CHASSIS_REFERENCE_H
#define CHASSIS_REFERENCE_H
#include "chassis_state.h"

/* 速度和腿长独立标记来源，避免把“当前模式”误当成所有目标的来源。 */
typedef enum
{
    REF_MOTION,
    REF_COLLISION,
    REF_JUMP,
    REF_CLIMB,
    REF_RECOVERY,
    REF_LINK_HOLD
} chassis_owner_e;
typedef struct
{
    float speed_m_s, distance_m, hold_m;
    float yaw_rad, yaw_rate_rad_s, roll_rad;
    float height_m, left_m, right_m, left_rad, right_rad;
    uint8_t lock, lock_state, yaw_lock;
    chassis_owner_e speed_owner, length_owner;
} chassis_reference_t;

static inline void chassis_set_speed(chassis_reference_t *ref, float speed_m_s, chassis_owner_e owner)
{
    ref->speed_m_s = speed_m_s;
    ref->speed_owner = owner;
}

static inline void chassis_set_lengths(chassis_reference_t *ref, float left_m, float right_m,
                                       chassis_owner_e owner)
{
    ref->left_m = left_m;
    ref->right_m = right_m;
    ref->length_owner = owner;
}

/* 所有行为完成后只提交一次，供控制器与旧调试表达式读取。 */
void chassis_reference_commit(chassis_reference_t *ref, chassis_posture_info_t *posture, uint8_t link_fresh);
#endif
