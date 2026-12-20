#ifndef GIMBAL_LINK_TX_H
#define GIMBAL_LINK_TX_H

#include "gimbal_cycle.h"

void gimbal_link_tx_init(void);
/* 一次发布完整发送帧：控制命令、运动快照和当拍诊断共用同一个序号。 */
void gimbal_link_tx_publish(const gimbal_tx_frame_t *frame);
/* 返回发布序号；out 为最近一次完整发送帧副本，序号为 0 表示尚未发布。 */
uint32_t gimbal_link_tx_snapshot(gimbal_tx_frame_t *out);
/* 发送前只做门控判断，不修改已经组合好的帧。返回 1 表示可以发送。 */
uint8_t gimbal_link_tx_check(const gimbal_tx_frame_t *frame, gimbal_motion_input_t latest,
                             uint32_t now_ms, gimbal_motion_tx_report_t *report);
void gimbal_link_tx_record_tx(gimbal_motion_tx_report_t report, uint8_t accepted);

#endif
