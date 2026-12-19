#ifndef DM_MOTOR_H
#define DM_MOTOR_H
#include "firmware_types.h"

enum { DM_CONTROL_MIT = 1, DM_CONTROL_SPEED = 3 };

typedef struct
{
    uint8_t ID;
    uint8_t state;
    int p_int;
    int v_int;
    int t_int;
    float pos;    //rad
    float vel;    //rad/s
    float torque; //N·m
    uint8_t mos_temperate;
    uint8_t rotor_temperate;
} dm_motor_measure_t;

uint8_t dm_decode_feedback(const uint8_t *data, uint8_t len, dm_motor_measure_t *out);
uint8_t dm_mode_ack(uint16_t id, uint16_t first_feedback_id, const uint8_t *data, uint8_t len);
void dm_pack_mit(uint8_t out[8], float position, float speed, float kp, float kd, float torque);
#endif
