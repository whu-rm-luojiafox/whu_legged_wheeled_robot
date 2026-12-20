#ifndef GIMBAL_REMOTE_MOTION_H
#define GIMBAL_REMOTE_MOTION_H

#include "gimbal_motion_link.h"
#include "remote_control.h"

typedef struct
{
    remote_input_t input;
    gimbal_motion_input_t motion;
} gimbal_remote_snapshot_t;

/* 同一个临界区内取得遥控快照和对应的运动状态，避免两次读取被同一帧更新分开。 */
void gimbal_remote_snapshot(gimbal_remote_snapshot_t *snapshot);
/* Task-context snapshot of the receive-side locomotion status. */
gimbal_motion_input_t gimbal_remote_motion_sample(void);

#endif
