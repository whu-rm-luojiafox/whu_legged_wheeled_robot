#ifndef LK_MOTOR_H
#define LK_MOTOR_H
#include "firmware_types.h"
void lk_pack_command(uint8_t out[8], uint8_t opcode, int16_t iq, int32_t value);
void lk_pack_group(uint8_t out[8], int16_t a, int16_t b, int16_t c, int16_t d);
#endif
