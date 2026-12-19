#ifndef GIMBAL_REMOTE_MOTION_H
#define GIMBAL_REMOTE_MOTION_H

#include "gimbal_motion_link.h"

/* Task-context snapshot of the receive-side locomotion status. */
gimbal_motion_input_t gimbal_remote_motion_sample(void);

#endif
