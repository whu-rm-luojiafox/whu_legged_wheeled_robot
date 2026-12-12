#ifndef CHASSIS_MOTION_H
#define CHASSIS_MOTION_H

#include "chassis_behavior.h"
#include "chassis_follow.h"
#include "chassis_position.h"
#include "chassis_parameters.h"
#include "chassis_reference.h"

extern chassis_follow_t chassis_follow;
extern chassis_position_t chassis_position;

/* 普通运动先确定平移，再处理退离、锁位、航向与横滚补偿。 */
void chassis_motion_update(const chassis_behavior_input_t *in, const chassis_motion_params_t *params,
                           chassis_reference_t *ref);
#endif
