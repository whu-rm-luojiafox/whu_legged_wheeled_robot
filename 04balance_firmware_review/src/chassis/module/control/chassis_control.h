#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "chassis_fwd.h"
#include "chassis_state.h"
#include "chassis_parameters.h"

/* 在底盘任务启动时初始化控制器状态。 */
void chassis_control_init(chassis_move_t *chassis);

/* 使用本轮反馈与目标计算虚拟力和力矩，dt_s 为相邻采样的实际间隔。 */
void chassis_control_calculate(chassis_move_t *chassis, const chassis_odometry_t *odometry,
                               const chassis_parameters_t *params, float dt_s);

/* 恢复模块修改完目标后调用一次，将虚拟力与力矩映射至关节。 */
void chassis_control_map(chassis_move_t *chassis, float dt_s);
float chassis_control_get_leg_angle_reference(void);
#endif
