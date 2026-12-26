#ifndef CHASSIS_MOTION_H
#define CHASSIS_MOTION_H

#include "chassis_behavior.h"
#include "chassis_collision.h"
#include "chassis_follow.h"
#include "chassis_position.h"
#include "chassis_parameters.h"
#include "chassis_reference.h"

extern chassis_follow_t chassis_follow;
extern chassis_position_t chassis_position;

/* 指针指向同一实例的持久状态，便于单独回放多组输入。 */
typedef struct
{
    chassis_follow_t *follow;
    chassis_position_t *position;
    chassis_collision_t *collision;
    float speed_m_s, move_deg;
    int8_t direction; /* +1 正行，-1 倒行，0 待选择 */
} chassis_motion_state_t;
void chassis_motion_reset(chassis_motion_state_t *state);

/* 普通运动先确定平移，再处理退离、锁位、航向与横滚补偿。 */
void chassis_motion_update(chassis_motion_state_t *state, const chassis_behavior_input_t *in,
                           const chassis_motion_params_t *params, chassis_reference_t *ref);
#endif
