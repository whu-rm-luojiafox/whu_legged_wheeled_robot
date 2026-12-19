#ifndef GIMBAL_CYCLE_H
#define GIMBAL_CYCLE_H

#include "remote_control.h"

/* 初始化云台运行状态和板间整帧发布器。 */
void gimbal_cycle_init(void);
/* 执行一拍：输入、指令、运动保护、模式、反馈、俯仰控制与发送。 */
void gimbal_cycle_step(const remote_input_t *remote);

#endif
