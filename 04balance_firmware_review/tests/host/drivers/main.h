#pragma once
#include "cmsis_os.h"
#define HAL_GetTick() (mock_ms)
#define GPIO_PIN_0 1
#define INT1_ACCEL_Pin 8
#define INT1_GYRO_Pin 16
#define DRDY_IST8310_Pin 32
void HAL_GPIO_EXTI_Callback(uint16_t pin);
#define __HAL_GPIO_EXTI_GENERATE_SWIT(pin) HAL_GPIO_EXTI_Callback(pin)
