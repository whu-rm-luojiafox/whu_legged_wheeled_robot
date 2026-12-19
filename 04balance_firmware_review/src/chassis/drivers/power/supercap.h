#ifndef SUPERCAP_H
#define SUPERCAP_H
#include "super_power_protocol.h"
uint8_t supercap_decode(const uint8_t *data, uint8_t len, super_power_receive_t *out);
void supercap_pack(uint8_t data[8], const super_power_t *command);
#endif
