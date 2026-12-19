/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
 * @file    can_receive.c
 * @brief   there is CAN interrupt function  to receive motor data,
 *             and CAN send function to send motor current to control motor.
 *             这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
 * @history
 *  Version    Date            Author          Modification
 *  V1.0.0     Dec-26-2018     RM              1. done
 *  V1.1.0     Nov-11-2019     RM              1. support hal lib
 *
  ****************************(C) COPYRIGHT 2019 DJI****************************
 */

#include "can_receive.h"
#include "gimbal_can_map.h"
#include "dji_motor.h"
#include "detect_task.h"
#include <string.h>

static motor_measure_t motor_chassis[DJI_SLOTS];
static volatile uint8_t color;
volatile uint32_t gimbal_can_tx_rejected;

_Static_assert((unsigned)CAN_FRICTION_RIGHT_ID == DJI_LAST_ID, "DJI motor slot mismatch");

void board_can_receive(bsp_can_bus_t bus, const bsp_can_frame_t *frame)
{
    if (bus == GIMBAL_LINK_BUS)
    {
        if (frame->id == CAN_referee_data && frame->len == 1)
            color = frame->data[0];
        return;
    }
    uint8_t slot;
    dji_feedback_t sample;
    if (bus != GIMBAL_MOTOR_BUS || frame->id == CAN_YAW_MOTOR_ID ||
        !dji_decode(frame->id, frame->data, frame->len, &slot, &sample))
        return;

    motor_measure_t *motor = &motor_chassis[slot];
    motor->last_ecd = motor->ecd;
    motor->ecd = sample.ecd;
    motor->speed_rpm = sample.speed_rpm;
    motor->given_current = sample.given_current;
    motor->temperate = sample.temperature;

    /* 两路摩擦轮没有独立的检测项，不能按数组下标续期拨弹或陀螺仪。 */
    if (frame->id <= CAN_3508_M4_ID)
        detect_hook(CHASSIS_MOTOR1_TOE + slot);
    else if (frame->id == CAN_PIT_MOTOR_ID)
        detect_hook(PITCH_GIMBAL_MOTOR_TOE);
}

static void send_frame(bsp_can_bus_t bus, const bsp_can_frame_t *frame)
{
    if (!bsp_can_send(bus, frame))
        ++gimbal_can_tx_rejected;
}

static void send_currents(uint16_t id, int16_t a, int16_t b, int16_t c, int16_t d)
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    dji_pack_currents(frame.data, a, b, c, d);
    send_frame(GIMBAL_MOTOR_BUS, &frame);
}

void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t left, int16_t right)
{
    send_currents(CAN_GIMBAL_ALL_ID, yaw, pitch, left, right);
}

void CAN_cmd_chassis_reset_ID(void)
{
    const bsp_can_frame_t frame = {.id = 0x700, .len = 8};
    send_frame(GIMBAL_MOTOR_BUS, &frame);
}

void CAN_cmd_chassis(int16_t a, int16_t b, int16_t c, int16_t d)
{
    send_currents(CAN_CHASSIS_ALL_ID, a, b, c, d);
}

/* 旧版板间帧仍可使用，邮箱满时计数并返回。 */
static void send_pair(uint16_t id, float a, float b)
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    memcpy(frame.data, &a, 4);
    memcpy(frame.data + 4, &b, 4);
    send_frame(GIMBAL_LINK_BUS, &frame);
}

void can_gimbal_chassis_data1(chassis_data_t *data)
{
    send_pair(CAN_gmbial_chassis_data1, data->vx_set, data->high_set);
}

void can_gimbal_chassis_data2(chassis_data_t *data)
{
    send_pair(CAN_gmbial_chassis_data2, data->wz_set, data->yaw_angle);
}

void can_gimbal_chassis_data3(chassis_data_t *data)
{
    bsp_can_frame_t frame = {.id = CAN_gmbial_chassis_data3, .len = 8};
    frame.data[0] = data->chassis_mode >> 8;
    frame.data[1] = data->chassis_mode;
    frame.data[2] = data->shoot_mode_rc >> 8;
    frame.data[3] = data->shoot_mode_rc;
    memcpy(frame.data + 4, &data->yaw_angle_set, 4);
    send_frame(GIMBAL_LINK_BUS, &frame);
}

void can_gimbal_chassis_data4(chassis_data_t *data)
{
    const bsp_can_frame_t frame = {.id = CAN_gimbal_chassis_data4, .len = 1, .data = {data->jump_flag}};
    send_frame(GIMBAL_LINK_BUS, &frame);
}

const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
    return &motor_chassis[CAN_YAW_MOTOR_ID - DJI_FIRST_ID];
}

/**
 * @brief 返回pitch 6020电机数据指针
 * @retval 电机数据指针
 */
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &motor_chassis[CAN_PIT_MOTOR_ID - DJI_FIRST_ID];
}

/**
 * @brief 返回左摩擦轮电机数据指针
 * @retval 电机数据指针
 */
const motor_measure_t *get_left_friction_motor_measure_point(void)
{
    return &motor_chassis[CAN_FRICTION_LEFT_ID - DJI_FIRST_ID];
}

/**
 * @brief 返回右摩擦轮电机数据指针
 * @retval 电机数据指针
 */
const motor_measure_t *get_right_friction_motor_measure_point(void)
{
    return &motor_chassis[CAN_FRICTION_RIGHT_ID - DJI_FIRST_ID];
}

/**
 * @brief 返回底盘电机 3508电机数据指针
 * @param[in] i: 电机编号,范围[0,3]
 * @retval 电机数据指针
 */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return i < 4 ? &motor_chassis[i] : NULL;
}

void get_enemy_color(uint8_t *enemy_color)
{
    *enemy_color = color;
}
