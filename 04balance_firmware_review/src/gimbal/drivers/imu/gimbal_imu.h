#ifndef GIMBAL_IMU_H
#define GIMBAL_IMU_H
typedef struct
{
    float accel[3], gyro[3], temperature;
} gimbal_imu_sample_t;

/* 在姿态任务中读取，单位依次为 m/s²、rad/s 和 °C。 */
void gimbal_imu_read(gimbal_imu_sample_t *out);
#endif
