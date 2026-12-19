#ifndef BSP_IMU_PWM_H
#define BSP_IMU_PWM_H
#include "firmware_types.h"

extern void imu_pwm_set(uint16_t pwm);

void imu_pwm_start(void);
void imu_pwm_set_limited(uint16_t pwm);
#endif
