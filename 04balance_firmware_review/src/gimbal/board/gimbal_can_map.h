#ifndef GIMBAL_CAN_MAP_H
#define GIMBAL_CAN_MAP_H
#include "bsp_can.h"

#define GIMBAL_MOTOR_BUS BSP_CAN1
#define GIMBAL_LINK_BUS BSP_CAN2

/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,
    CAN_FRICTION_LEFT_ID = 0x207,
    CAN_FRICTION_RIGHT_ID = 0x208,
    CAN_YAW_MOTOR_ID = 0x205,
    CAN_PIT_MOTOR_ID = 0x206,
    CAN_GIMBAL_ALL_ID = 0x1FF,
    CAN_gmbial_chassis_data1 = 0x01,
    CAN_gmbial_chassis_data2 = 0x02,
    CAN_gmbial_chassis_data3 = 0x03,
    CAN_gimbal_chassis_data4 = 0x04,
    CAN_referee_data = 0x05,

} can_msg_id_e;
#endif
