#ifndef CHASSIS_POWER_H
#define CHASSIS_POWER_H
/* 历史目标缩放系数，仅在生成普通目标时使用一次。 */
extern float Plimit, Wlimit;
float chassis_scale_translation(float speed_m_s);
float chassis_scale_yaw(float rate_rad_s);
#endif
