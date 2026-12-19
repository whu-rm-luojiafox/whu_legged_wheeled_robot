#include "bsp_imu_pwm.h"
#include "tim.h"
#include "main.h"

void imu_pwm_set(uint16_t pwm)
{
    __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, pwm);
}

void imu_pwm_start(void)
{
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
}

void imu_pwm_set_limited(uint16_t pwm)
{
    const uint32_t period = htim10.Instance->ARR;
    imu_pwm_set(pwm > period ? (uint16_t)period : pwm);
}
