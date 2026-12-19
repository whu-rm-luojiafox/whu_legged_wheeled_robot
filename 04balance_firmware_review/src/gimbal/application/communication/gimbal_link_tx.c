#include "gimbal_link_tx.h"
#include "cmsis_os.h"

/* 单写者发布、任意任务读取。临界区长度只覆盖 48 字节命令帧。 */
static chassis_data_t published_command;
static uint32_t published_sequence;

void gimbal_link_tx_init(void)
{
    taskENTER_CRITICAL();
    published_command = (chassis_data_t){0};
    published_sequence = 0u;
    taskEXIT_CRITICAL();
}

void gimbal_link_tx_publish(const chassis_data_t *command)
{
    if (command == 0)
        return;

    taskENTER_CRITICAL();
    published_command = *command;
    ++published_sequence;
    taskEXIT_CRITICAL();
}

uint32_t gimbal_link_tx_snapshot(chassis_data_t *out)
{
    if (out == 0)
        return 0u;

    taskENTER_CRITICAL();
    *out = published_command;
    const uint32_t sequence = published_sequence;
    taskEXIT_CRITICAL();
    return sequence;
}
