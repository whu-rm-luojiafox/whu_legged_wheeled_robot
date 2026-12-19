#include "dji_motor.h"

uint8_t dji_decode(uint16_t id, const uint8_t *data, uint8_t len, uint8_t *slot, dji_feedback_t *out)
{
    if (id < DJI_FIRST_ID || id > DJI_LAST_ID || len != 8 || !data || !slot || !out)
        return 0;
    *slot = (uint8_t)(id - DJI_FIRST_ID);
    out->ecd = (uint16_t)((data[0] << 8) | data[1]);
    out->speed_rpm = (int16_t)((data[2] << 8) | data[3]);
    out->given_current = (int16_t)((data[4] << 8) | data[5]);
    out->temperature = data[6];
    return 1;
}

void dji_pack_currents(uint8_t data[8], int16_t a, int16_t b, int16_t c, int16_t d)
{
    const int16_t values[] = {a, b, c, d};
    for (unsigned i = 0; i < 4; ++i)
    {
        data[2 * i] = (uint8_t)((uint16_t)values[i] >> 8);
        data[2 * i + 1] = (uint8_t)values[i];
    }
}
