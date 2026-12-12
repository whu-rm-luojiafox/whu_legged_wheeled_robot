#ifndef CHASSIS_MOTION_H
#define CHASSIS_MOTION_H

#include "chassis_fwd.h"
#include "chassis_position.h"

/* 普通运动目标；不负责状态估计、跳跃或攀爬状态机。 */
void chassis_motion_update(chassis_move_t *chassis, float dt_s);

#endif
