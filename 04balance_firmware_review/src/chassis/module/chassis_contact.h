#ifndef CHASSIS_CONTACT_H
#define CHASSIS_CONTACT_H
#include "chassis_fwd.h"

/* 更新轮端支撑力与左右接地状态。调用前需完成本周期的姿态观测。 */
void chassis_contact_update(chassis_move_t *chassis, uint32_t now);
#endif
