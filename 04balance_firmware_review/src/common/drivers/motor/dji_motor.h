#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H
#include "firmware_types.h"

enum { DJI_FIRST_ID = 0x201, DJI_LAST_ID = 0x208, DJI_SLOTS = DJI_LAST_ID - DJI_FIRST_ID + 1 };
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperature;
} dji_feedback_t;

/* 失败时保持输出不变。slot 是相对 0x201 的零基下标。 */
uint8_t dji_decode(uint16_t id, const uint8_t *data, uint8_t len, uint8_t *slot, dji_feedback_t *out);
void dji_pack_currents(uint8_t data[8], int16_t a, int16_t b, int16_t c, int16_t d);
#endif
