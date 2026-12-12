#ifndef CHASSIS_STEP_H
#define CHASSIS_STEP_H
#include "chassis_fwd.h"

/* 输入为本拍已采集的反馈、指令、时间及驱动状态。无阻塞，无总线访问。 */
void chassis_step(chassis_move_t *chassis, float dt_s, uint8_t mit_mask, uint8_t link_fresh);

#endif
