/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
 * @file    can_receive.h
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

#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "firmware_types.h"

#include "robot_link_types.h"

typedef RC_chassis_mode_e chassis_mode_e;
#define CHASSIS_MODE_ON CHASSIS_MOVE_ON

// rm motor data
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;
    uint32_t last_time;
    fp32 angle;
} motor_measure_t;

void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t left, int16_t right);
void CAN_cmd_chassis_reset_ID(void);
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void);
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void);
const motor_measure_t *get_left_friction_motor_measure_point(void);
const motor_measure_t *get_right_friction_motor_measure_point(void);
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);
void get_enemy_color(uint8_t *enemy_color);

#endif
