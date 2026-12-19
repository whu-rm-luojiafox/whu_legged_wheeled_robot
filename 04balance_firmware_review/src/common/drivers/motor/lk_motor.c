#include "lk_motor.h"

static void store16(uint8_t *out, uint16_t value)
{
    out[0] = value;
    out[1] = value >> 8;
}

void lk_pack_command(uint8_t out[8], uint8_t opcode, int16_t iq, int32_t value)
{
    store16(out, opcode);
    store16(out + 2, opcode == 0xa2 ? iq : 0);
    store16(out + 4, opcode == 0xa1 ? (uint16_t)iq : (uint16_t)value);
    store16(out + 6, (uint32_t)value >> 16);
}

void lk_pack_group(uint8_t out[8], int16_t a, int16_t b, int16_t c, int16_t d)
{
    store16(out, a);
    store16(out + 2, b);
    store16(out + 4, c);
    store16(out + 6, d);
}
