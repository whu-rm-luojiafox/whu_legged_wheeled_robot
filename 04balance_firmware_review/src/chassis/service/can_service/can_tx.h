#ifndef CHASSIS_CAN_TX_H
#define CHASSIS_CAN_TX_H
#include "chassis_can_map.h"
uint8_t chassis_can_send(bsp_can_bus_t bus, const bsp_can_frame_t *frame);
#endif
