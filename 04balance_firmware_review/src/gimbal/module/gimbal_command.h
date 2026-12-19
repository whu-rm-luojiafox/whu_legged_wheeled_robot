#ifndef GIMBAL_COMMAND_H
#define GIMBAL_COMMAND_H

#include <stdint.h>
#include "gimbal_fwd.h"
#include "robot_link_types.h"

/* Initialize the outgoing chassis command, then update it once per gimbal
 * iteration, before feedback refresh (the original scheduler order). */
void gimbal_command_init(chassis_data_t *command);
void gimbal_command_reset(gimbal_control_t *control);
void gimbal_command_update(gimbal_control_t *control, chassis_data_t *command);

#endif
