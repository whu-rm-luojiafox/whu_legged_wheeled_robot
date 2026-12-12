#include "chassis_power.h"
float Plimit = 1.0f;
float Wlimit = 1.0f;

float chassis_scale_translation(float speed_m_s)
{
    return speed_m_s * Plimit;
}

float chassis_scale_yaw(float rate_rad_s)
{
    return rate_rad_s * Wlimit;
}
