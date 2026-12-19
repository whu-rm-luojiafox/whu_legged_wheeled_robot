#ifndef MIT_FIELD_H
#define MIT_FIELD_H
#include "firmware_types.h"

static inline uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;

    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static inline float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

static inline void mit_pack(uint8_t out[8], uint16_t p, uint16_t v, uint16_t kp, uint16_t kd, uint16_t t)
{
    out[0] = p >> 8;
    out[1] = p;
    out[2] = v >> 4;
    out[3] = ((v & 0xf) << 4) | (kp >> 8);
    out[4] = kp;
    out[5] = kd >> 4;
    out[6] = ((kd & 0xf) << 4) | (t >> 8);
    out[7] = t;
}
#endif
