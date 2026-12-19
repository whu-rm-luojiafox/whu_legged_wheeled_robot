/* Build-time guards for existing packed layouts during compiler migration.
 * These sizes describe this repository's protocol version.
 */
#include <stddef.h>
#include "referee.h"
#include "remote_control.h"

#define CHECK_LAYOUT(name, condition) typedef char name[(condition) ? 1 : -1]
CHECK_LAYOUT(game_status_size, sizeof(game_status_t) == 11);
CHECK_LAYOUT(game_status_timestamp_offset, offsetof(game_status_t, SyncTimeStamp) == 3);
CHECK_LAYOUT(robot_status_size, sizeof(robot_status_t) == 13);
CHECK_LAYOUT(power_heat_size, sizeof(power_heat_data_t) == 14);
CHECK_LAYOUT(shoot_data_size, sizeof(shoot_data_t) == 7);
CHECK_LAYOUT(shoot_speed_offset, offsetof(shoot_data_t, inital_speed) == 3);
CHECK_LAYOUT(remote_channel_capacity, sizeof(((remote_input_t *)0)->rc.ch) ==
             REMOTE_INPUT_CHANNEL_COUNT * sizeof(int16_t));
CHECK_LAYOUT(remote_switch_capacity, sizeof(((remote_input_t *)0)->rc.s) == REMOTE_INPUT_SWITCH_COUNT);
