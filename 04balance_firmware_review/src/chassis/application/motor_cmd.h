#ifndef MOTOR_CMD_H
#define MOTOR_CMD_H

#include "chassis_fwd.h"

void motor_cmd_task(void const *pvParameters);
uint8_t chassis_motor_ready_mask(uint8_t mode);
void chassis_motor_send(chassis_move_t *chassis);
#endif
