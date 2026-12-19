/**
  ****************************(C) WHU_BALANCE_GIMBAL****************************
  * @file    gimbal_task.c
  * @brief   云台 RTOS 任务入口；周期逻辑位于 gimbal_cycle.c。
  *
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *  V2.0.0     Nov-16-2025     xzicr           增加控制模块
  *  V2.1.0     Dec-19-2026     xzicr           任务入口与周期逻辑分离
  ****************************(C)WHU_BALANCE_GIMBAL****************************
  */

#include "gimbal_task.h"
#include "gimbal_cycle.h"
#include "gimbal_config.h"
#include "remote_control.h"
#include "cmsis_os.h"

void gimbal_task(void const *pvParameters)
{
    (void)pvParameters;
    vTaskDelay(GIMBAL_TASK_INIT_TIME);

    gimbal_cycle_init();
    while (1)
    {
        remote_input_t remote;
        remote_input_read(&remote);
        gimbal_cycle_step(&remote);
        vTaskDelay(GIMBAL_CONTROL_TIME);
    }
}
