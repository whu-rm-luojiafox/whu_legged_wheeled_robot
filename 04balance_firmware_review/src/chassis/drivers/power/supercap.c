#include "supercap.h"
#include <string.h>

_Static_assert(sizeof(super_power_t) == 8, "Supercap command size");

uint8_t supercap_decode(const uint8_t *data, uint8_t len, super_power_receive_t *out)
{
    if (!data || !out || len != 8)
        return 0;
    out->statusCode = data[0];
    out->chassisPower = (uint16_t)((((data[2] << 8) | data[1]) - 16384) / 64);
    out->refereePower = (uint16_t)((((data[4] << 8) | data[3]) - 16384) / 64);
    out->chassisPowerLimit = (data[6] << 8) | data[5];
    out->capEnergy = data[7];
    return 1;
}

void supercap_pack(uint8_t data[8], const super_power_t *command)
{
    memcpy(data, command, 8);
}
