/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file    gimbal_task.h
  * @brief   云台任务入口与只读状态接口。
  *
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *  V2.0.0     Dec-19-2026     xzicr           分离运行状态并移除可写全局指针
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "firmware_types.h"
#include "gimbal_state.h"

/* 供显示、自瞄等任务读取的临界区快照。 */
void gimbal_state_snapshot(gimbal_public_state_t *state);

/**
 * @brief 云台任务，间隔 GIMBAL_CONTROL_TIME 1ms
 * gimbal task, osDelay GIMBAL_CONTROL_TIME (1ms)
 * @param[in] pvParameters: 空
 *            null
 */
extern void gimbal_task(void const *pvParameters);

#endif
