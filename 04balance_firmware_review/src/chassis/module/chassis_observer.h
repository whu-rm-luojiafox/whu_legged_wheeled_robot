#ifndef CHASSIS_OBSERVER_H
#define CHASSIS_OBSERVER_H

#include "chassis_fwd.h"

/* 速度以车体前方为正，单位 m/s。距离是速度对时间的积分，单位 m。 */
typedef struct
{
    uint8_t sample_valid;
    uint8_t stationary_filter;
    float stationary_time_s;
    float forward_accel_m_s2;
    float speed_m_s;
    float distance_m;
} chassis_odometry_t;
extern chassis_odometry_t chassis_odometry;
typedef struct
{
    uint32_t sequence[4], age_ms[4];
    uint8_t fresh_mask, state[4];
} chassis_joint_status_t;
extern chassis_joint_status_t chassis_joint_status;

/* 绑定反馈指针并清零里程积分。 */
void chassis_observer_init(chassis_move_t *chassis);

/* 每轮先更新反馈与里程估计，再由模式和控制模块读取。 */
void chassis_observer_update(chassis_move_t *chassis, float dt_s);
#endif
