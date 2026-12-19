/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       ins_task.c/h
  * @brief      use bmi088 to calculate the euler angle. no use ist8310, so only
  *             enable data ready pin to save cpu time.enalbe bmi088 data ready
  *             enable spi DMA to save the time spi transmit
  *             主要利用陀螺仪bmi088，磁力计ist8310，完成姿态解算，得出欧拉角，
  *             提供通过bmi088的data ready 中断完成外部触发，减少数据等待延迟
  *             通过DMA的SPI传输节约CPU时间.
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V2.0.0     Nov-11-2019     RM              1. support bmi088, but don't support mpu6500
  *
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "ins_task.h"
#include "cmsis_os.h"
#include "bsp_imu_pwm.h"
#include "imu_acquisition.h"
#include "pid.h"
#include "ahrs.h"
#include <math.h>
#include "calibrate_task.h"

#define TEMPERATURE_PID_KP 1600.0f //温度控制PID的kp
#define TEMPERATURE_PID_KI 0.2f    //温度控制PID的ki
#define TEMPERATURE_PID_KD 0.0f    //温度控制PID的kd

#define TEMPERATURE_PID_MAX_OUT 4500.0f  //温度控制PID的max_out
#define TEMPERATURE_PID_MAX_IOUT 4400.0f //温度控制PID的max_iout

#define MPU6500_TEMP_PWM_MAX 5000 //mpu6500控制温度的设置TIM的重载值，即给PWM最大为 MPU6500_TEMP_PWM_MAX - 1

#define INS_TASK_INIT_TIME 7 //任务开始初期 delay 一段时间

#define IMU_temp_PWM(pwm) imu_pwm_set(pwm) //pwm给定

#define BMI088_BOARD_INSTALL_SPIN_MATRIX {-1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}

#define IST8310_BOARD_INSTALL_SPIN_MATRIX {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}

/**
  * @brief          旋转陀螺仪,加速度计和磁力计,并计算零漂,因为设备有不同安装方式
  * @param[out]     gyro: 加上零漂和旋转
  * @param[out]     accel: 加上零漂和旋转
  * @param[out]     mag: 加上零漂和旋转
  * @param[in]      raw: 传感器采样
  * @retval         none
  */
static void imu_apply_calibration(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const imu_sample_t *raw);

/**
  * @brief          控制bmi088的温度
  * @param[in]      temp:bmi088的温度
  * @retval         none
  */
static void imu_temp_control(fp32 temp);

static imu_sample_t sample;
fp32 gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 gyro_offset[3];
fp32 gyro_cali_offset[3];

fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 accel_offset[3];

fp32 mag_scale_factor[3][3] = {IST8310_BOARD_INSTALL_SPIN_MATRIX};
fp32 mag_offset[3];

static uint8_t first_temperate;
static const fp32 imu_temp_PID[3] = {TEMPERATURE_PID_KP, TEMPERATURE_PID_KI, TEMPERATURE_PID_KD};
static pid_type_def imu_temp_pid;

static const float timing_time = 0.001f; //tast run time , unit s.任务运行的时间 单位 s

//加速度计低通滤波
static fp32 accel_filter_1[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_filter_2[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_filter_3[3] = {0.0f, 0.0f, 0.0f};
static const fp32 accel_filter_coefficients[3] = {1.929454039488895f, -0.93178349823448126f,
                                                  0.002329458745586203f};

static fp32 INS_gyro[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_mag[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f}; //euler angle, unit rad.欧拉角 单位 rad

//获得完整pitch范围
static fp32 quaternion_to_full_pitch(const fp32 q[4])
{
    const fp32 sinPitch = 2.0f * (q[0] * q[2] - q[1] * q[3]);
    const fp32 cosPitch = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];

    return atan2f(sinPitch, cosPitch); // -π～π，单位 rad
}

/* 先读取一组同步数据建立姿态与滤波初值，再交给 SPI DMA。 */
static void initialize_imu(void)
{
    osDelay(INS_TASK_INIT_TIME);
    imu_sample_init(&sample);
    imu_apply_calibration(INS_gyro, INS_accel, INS_mag, &sample);

    PID_init(&imu_temp_pid, PID_POSITION, imu_temp_PID, TEMPERATURE_PID_MAX_OUT, TEMPERATURE_PID_MAX_IOUT);
    AHRS_init(INS_quat, INS_accel, INS_mag);

    for (uint8_t axis = 0; axis < 3; ++axis)
        accel_filter_1[axis] = accel_filter_2[axis] = accel_filter_3[axis] = INS_accel[axis];

    imu_sampling_start();
}

uint8_t ins_feedback_fresh(uint32_t max_age_ms)
{
    return imu_sampling_fresh(max_age_ms);
}

/* 逐轴更新二阶滤波器，保留原有的历史值更新顺序。 */
static void update_attitude(void)
{
    imu_apply_calibration(INS_gyro, INS_accel, INS_mag, &sample);
    for (uint8_t axis = 0; axis < 3; ++axis)
    {
        accel_filter_1[axis] = accel_filter_2[axis];
        accel_filter_2[axis] = accel_filter_3[axis];
        accel_filter_3[axis] = accel_filter_2[axis] * accel_filter_coefficients[0] +
                               accel_filter_1[axis] * accel_filter_coefficients[1] +
                               INS_accel[axis] * accel_filter_coefficients[2];
    }

    AHRS_update(INS_quat, timing_time, INS_gyro, accel_filter_3, INS_mag);
    get_angle(INS_quat, INS_angle + INS_YAW_ADDRESS_OFFSET, INS_angle + INS_PITCH_ADDRESS_OFFSET,
              INS_angle + INS_ROLL_ADDRESS_OFFSET);
    /* 使用全范围俯仰角，单位 rad。 */
    INS_angle[INS_PITCH_ADDRESS_OFFSET] = quaternion_to_full_pitch(INS_quat);
}

void INS_task(void const *pvParameters)
{
    initialize_imu();
    while (1)
    {
        if (imu_wait_sample(&sample))
            imu_temp_control(sample.temperature);
        update_attitude();
    }
}

/**
  * @brief          旋转陀螺仪,加速度计和磁力计,并计算零漂,因为设备有不同安装方式
  * @param[out]     gyro: 加上零漂和旋转
  * @param[out]     accel: 加上零漂和旋转
  * @param[out]     mag: 加上零漂和旋转
  * @param[in]      raw: 传感器采样
  * @retval         none
  */
static void imu_apply_calibration(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const imu_sample_t *raw)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] = raw->gyro[0] * gyro_scale_factor[i][0] + raw->gyro[1] * gyro_scale_factor[i][1] +
                  raw->gyro[2] * gyro_scale_factor[i][2] + gyro_offset[i];
        accel[i] = raw->accel[0] * accel_scale_factor[i][0] + raw->accel[1] * accel_scale_factor[i][1] +
                   raw->accel[2] * accel_scale_factor[i][2] + accel_offset[i];
        mag[i] = raw->mag[0] * mag_scale_factor[i][0] + raw->mag[1] * mag_scale_factor[i][1] +
                 raw->mag[2] * mag_scale_factor[i][2] + mag_offset[i];
    }
}

/**
  * @brief          控制bmi088的温度
  * @param[in]      temp:bmi088的温度
  * @retval         none
  */
static void imu_temp_control(fp32 temp)
{
    uint16_t tempPWM;
    static uint8_t temp_constant_time = 0;
    if (first_temperate)
    {
        PID_calc(&imu_temp_pid, temp, get_control_temperature());
        if (imu_temp_pid.out < 0.0f)
        {
            imu_temp_pid.out = 0.0f;
        }
        tempPWM = (uint16_t)imu_temp_pid.out;
        IMU_temp_PWM(tempPWM);
    }
    else
    {
        //在没有达到设置的温度，一直最大功率加热
        //in beginning, max power
        if (temp > get_control_temperature())
        {
            temp_constant_time++;
            if (temp_constant_time > 200)
            {
                //达到设置温度，将积分项设置为一半最大功率，加速收敛
                //
                first_temperate = 1;
                imu_temp_pid.Iout = MPU6500_TEMP_PWM_MAX / 2.0f;
            }
        }

        IMU_temp_PWM(MPU6500_TEMP_PWM_MAX - 1);
    }
}

/**
  * @brief          计算陀螺仪零漂
  * @param[out]     gyro_offset:计算零漂
  * @param[in]      gyro:角速度数据
  * @param[out]     offset_time_count: 自动加1
  * @retval         none
  */
void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count)
{
    if (gyro_offset == NULL || gyro == NULL || offset_time_count == NULL)
    {
        return;
    }

    gyro_offset[0] = gyro_offset[0] - 0.0003f * gyro[0];
    gyro_offset[1] = gyro_offset[1] - 0.0003f * gyro[1];
    gyro_offset[2] = gyro_offset[2] - 0.0003f * gyro[2];
    (*offset_time_count)++;
}

/**
  * @brief          校准陀螺仪
  * @param[out]     陀螺仪的比例因子，1.0f为默认值，不修改
  * @param[out]     陀螺仪的零漂，采集陀螺仪的静止的输出作为offset
  * @param[out]     陀螺仪的时刻，每次在gyro_offset调用会加1,
  * @retval         none
  */
void ins_calibrate_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count)
{
    if (*time_count == 0)
    {
        gyro_offset[0] = gyro_cali_offset[0];
        gyro_offset[1] = gyro_cali_offset[1];
        gyro_offset[2] = gyro_cali_offset[2];
    }
    gyro_offset_calc(gyro_offset, INS_gyro, time_count);

    cali_offset[0] = gyro_offset[0];
    cali_offset[1] = gyro_offset[1];
    cali_offset[2] = gyro_offset[2];
    cali_scale[0] = 1.0f;
    cali_scale[1] = 1.0f;
    cali_scale[2] = 1.0f;
}

/**
  * @brief          校准陀螺仪设置，将从flash或者其他地方传入校准值
  * @param[in]      陀螺仪的比例因子，1.0f为默认值，不修改
  * @param[in]      陀螺仪的零漂
  * @retval         none
  */
void ins_set_gyro_calibration(fp32 cali_scale[3], fp32 cali_offset[3])
{
    gyro_cali_offset[0] = cali_offset[0];
    gyro_cali_offset[1] = cali_offset[1];
    gyro_cali_offset[2] = cali_offset[2];
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

/**
  * @brief          获取四元数
  * @param[in]      none
  * @retval         INS_quat的指针
  */
const fp32 *ins_get_quaternion(void)
{
    return INS_quat;
}
/**
  * @brief          获取欧拉角, 0:yaw, 1:pitch, 2:roll 单位 rad
  * @param[in]      none
  * @retval         INS_angle的指针
  */
const fp32 *ins_get_angles(void)
{
    return INS_angle;
}

/**
  * @brief          获取角速度,0:x轴, 1:y轴, 2:roll轴 单位 rad/s
  * @param[in]      none
  * @retval         INS_gyro的指针
  */
extern const fp32 *get_gyro_data_point(void)
{
    return INS_gyro;
}
/**
  * @brief          获取加速度,0:x轴, 1:y轴, 2:roll轴 单位 m/s2
  * @param[in]      none
  * @retval         INS_accel的指针
  */
extern const fp32 *get_accel_data_point(void)
{
    return INS_accel;
}
/**
  * @brief          获取加速度,0:x轴, 1:y轴, 2:roll轴 单位 ut
  * @param[in]      none
  * @retval         INS_mag的指针
  */
extern const fp32 *get_mag_data_point(void)
{
    return INS_mag;
}

/* 姿态任务优先级较高，控制任务一次取得整组量，避免跨帧。 */
uint8_t ins_snapshot(ins_snapshot_t *out, uint32_t max_age_ms)
{
    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 3; ++i)
    {
        out->angles[i] = INS_angle[i];
        out->gyro[i] = INS_gyro[i];
        out->accel[i] = INS_accel[i];
    }
    const uint8_t fresh = ins_feedback_fresh(max_age_ms);
    taskEXIT_CRITICAL();
    return fresh;
}
