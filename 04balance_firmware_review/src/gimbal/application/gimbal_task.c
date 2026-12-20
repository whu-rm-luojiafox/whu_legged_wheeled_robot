/**
  ****************************(C) WHU_BALANCE_GIMBAL****************************
  * @file    gimbal_task.c
  * @brief   云台 RTOS 任务入口；设备读写位于 gimbal_runtime.c。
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
#include "gimbal_runtime.h"
#include "gimbal_config.h"
#include "cmsis_os.h"

void gimbal_task(void const *pvParameters)
{
    (void)pvParameters;
    vTaskDelay(GIMBAL_TASK_INIT_TIME);

    gimbal_runtime_init();
    while (1)
    {
        gimbal_runtime_step();
        vTaskDelay(GIMBAL_CONTROL_TIME);
    }
}
