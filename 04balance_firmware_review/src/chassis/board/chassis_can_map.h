#ifndef CHASSIS_CAN_MAP_H
#define CHASSIS_CAN_MAP_H
#include "bsp_can.h"

#define JOINT_BUS BSP_CAN1
#define WHEEL_BUS BSP_CAN2
#define AUX_BUS BSP_CAN1
#define LINK_BUS BSP_CAN2

/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,

    CAN_YAW_MOTOR_ID = 0x205,
    CAN_PIT_MOTOR_ID = 0x206,
    CAN_TRIGGER_MOTOR_ID = 0x207,
    CAN_GIMBAL_ALL_ID = 0x1FF,
    CAN_chassis_gimbal_ID = 0x123,
    CAN_referee_data = 0x05,

    CAN_LK_MOTOR_ID1 = 0x141,

    CAN_DM_CLEAR_ERROR_ID = 0x7FF,

    CAN_DM_MOTOR_ID1 = 0x11,
    CAN_DM_MOTOR_ID2 = 0x12,
    CAN_DM_MOTOR_ID3 = 0x13,
    CAN_DM_MOTOR_ID4 = 0x14,

    CAN_SuperPower_ID = 0x52,
    CAN_SUPERCAP_COMMAND_ID = 0x61,

} can_msg_id_e;

#endif
