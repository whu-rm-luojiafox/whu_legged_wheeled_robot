#ifndef CHASSIS_MODE_H
#define CHASSIS_MODE_H

#include "chassis_fwd.h"
#include "chassis_state.h"
#include "chassis_reference.h"

/* 模式和跳跃/起立目标；普通运动目标之后、攀爬覆盖之前调用 chassis_mode_set_targets。 */
void chassis_mode_init(chassis_move_t *chassis);
void chassis_mode_update(chassis_move_t *chassis, uint32_t now);
void chassis_mode_set_targets(const chassis_mode_state_t *mode, float prepare_rad, chassis_reference_t *ref);
uint8_t chassis_is_enabled_on_ground(const chassis_move_t *chassis);
uint8_t chassis_is_balancing_on_ground(const chassis_move_t *chassis);
#endif
