#ifndef GIMBAL_LINK_TX_H
#define GIMBAL_LINK_TX_H

#include "robot_link_types.h"

void gimbal_link_tx_init(void);
/* 发布一个已经完成的本周期整帧；读取方只拿到完整副本。 */
void gimbal_link_tx_publish(const chassis_data_t *command);
/* 返回发布序号；out 为最近一次发布整帧的完整副本。 */
uint32_t gimbal_link_tx_snapshot(chassis_data_t *out);

#endif
