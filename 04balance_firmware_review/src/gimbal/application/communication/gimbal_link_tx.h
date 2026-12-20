#ifndef GIMBAL_LINK_TX_H
#define GIMBAL_LINK_TX_H

#include "gimbal_cycle.h"

void gimbal_link_tx_init(void);
/* 一次发布完整发送帧：控制命令、运动快照和当拍诊断共用同一个序号。 */
void gimbal_link_tx_publish(const gimbal_tx_frame_t *frame);
/* 返回是否取得有效发布帧；序号在 out->sequence 中，零是允许回绕到的正常值。 */
uint8_t gimbal_link_tx_snapshot(gimbal_tx_frame_t *out);
/* 发送前只做门控判断，不修改已经组合好的帧。返回 1 表示可以发送。 */
uint8_t gimbal_link_tx_check(const gimbal_tx_frame_t *frame, gimbal_motion_input_t latest,
                             uint32_t now_ms, gimbal_motion_tx_report_t *report);
void gimbal_link_tx_record_tx(gimbal_motion_tx_report_t report, uint8_t accepted);
/* 调试快照：与 UART 任务共享最近一次发送诊断，写入和读取都在临界区内。 */
void gimbal_link_tx_diagnostics_snapshot(gimbal_motion_tx_diagnostics_t *diagnostics,
                                         uint8_t *blockers);

#endif
