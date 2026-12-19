#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H
#include "firmware_types.h"

//=======电机数据结构体==========
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm; //rpm
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;
    fp32 angle;
    int32_t ecd_count;
    uint32_t last_update_time;
} motor_measure_t;

#endif
