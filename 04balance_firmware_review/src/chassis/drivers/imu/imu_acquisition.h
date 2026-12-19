#ifndef IMU_ACQUISITION_H
#define IMU_ACQUISITION_H
#include "firmware_types.h"

typedef struct
{
    float gyro[3], accel[3], mag[3], temperature;
} imu_sample_t;

/* 单个姿态任务持有 sample。同步首帧用于滤波初值，之后仅更新已完成的通道。 */
void imu_sample_init(imu_sample_t *sample);
void imu_sampling_start(void);
uint8_t imu_wait_sample(imu_sample_t *sample); /* 返回 1 表示温度也有新数据 */
uint8_t imu_sampling_fresh(uint32_t max_age_ms);
#endif
