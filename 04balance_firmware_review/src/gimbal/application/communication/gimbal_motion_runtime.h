#ifndef GIMBAL_MOTION_RUNTIME_H
#define GIMBAL_MOTION_RUNTIME_H

#include "gimbal_motion_cycle.h"

void gimbal_motion_runtime_init(void);
void gimbal_motion_runtime_publish(chassis_data_t *command, gimbal_motion_input_t source_before);
gimbal_motion_tx_report_t gimbal_motion_runtime_prepare_tx(chassis_data_t *frame);
void gimbal_motion_runtime_record_tx(gimbal_motion_tx_report_t attempt, uint8_t accepted);

#endif
