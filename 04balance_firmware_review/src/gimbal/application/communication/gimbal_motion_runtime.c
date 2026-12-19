#include "gimbal_motion_runtime.h"
#include "gimbal_remote_motion.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

/* 由云台任务拥有运动周期，UART 任务读取已发布的快照并记录提交结果。 */
gimbal_motion_cycle_t gimbal_motion_cycle;
gimbal_motion_tx_diagnostics_t gimbal_motion_tx_diagnostics;
volatile uint8_t gimbal_motion_tx_blockers = GIMBAL_MOTION_NO_PUBLICATION;
static gimbal_motion_publication_t published_motion;

void gimbal_motion_runtime_init(void)
{
    gimbal_motion_cycle_init(&gimbal_motion_cycle);
    taskENTER_CRITICAL();
    published_motion = (gimbal_motion_publication_t){0};
    taskEXIT_CRITICAL();
}

void gimbal_motion_runtime_publish(chassis_data_t *command, gimbal_motion_input_t source_before)
{
    const gimbal_motion_input_t source_after = gimbal_remote_motion_sample();
    gimbal_motion_publication_t next;
    if (gimbal_motion_cycle_step(&gimbal_motion_cycle, command, source_before, source_after, HAL_GetTick(), &next))
    {
        taskENTER_CRITICAL();
        published_motion = next;
        taskEXIT_CRITICAL();
    }
}

gimbal_motion_tx_report_t gimbal_motion_runtime_prepare_tx(chassis_data_t *frame)
{
    taskENTER_CRITICAL();
    const gimbal_motion_publication_t motion = published_motion;
    taskEXIT_CRITICAL();
    const gimbal_motion_input_t latest = gimbal_remote_motion_sample();
    return gimbal_motion_cycle_prepare_tx(frame, &motion, latest, HAL_GetTick());
}

void gimbal_motion_runtime_record_tx(gimbal_motion_tx_report_t attempt, uint8_t accepted)
{
    gimbal_motion_tx_blockers = attempt.blockers;
    gimbal_motion_cycle_record_tx(&gimbal_motion_tx_diagnostics, attempt, accepted);
}
