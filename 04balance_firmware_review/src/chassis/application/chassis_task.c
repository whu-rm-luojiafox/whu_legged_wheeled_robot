#include "chassis_task.h"
#include "chassis_config.h"
#include "chassis_observer.h"
#include "chassis_mode.h"
#include "chassis_step.h"
#include "chassis_control.h"
#include "chassis_diagnostics.h"
#include "motor_cmd.h"
#include "uart_receive.h"
#include "FreeRTOS.h"
#include "task.h"

_Static_assert(configTICK_RATE_HZ == 1000, "Joint send spacing and chassis timers require a 1 ms RTOS tick");
chassis_move_t chassis_move;
float chassis_control_dt_s;
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t chassis_high_water;
#endif

/* 电机依次使能，间隔沿用实车调试值，随后绑定反馈并初始化各控制模块。 */
static void chassis_init(chassis_move_t *chassis)
{
    vTaskDelay(3000);
    for (uint8_t id = 1; id <= 4; ++id)
    {
        /* 上电先选择 MIT，摆腿时由发送模块成组切换。 */
        CAN_dm_request_control_mode(id, DM_CONTROL_MIT);
        vTaskDelay(2);
        CAN_dm_enable(id);
        vTaskDelay(2);
    }
    chassis->chassis_data_ = get_Uart_Chassisdata_point();
    chassis_mode_init(chassis);
    chassis_control_init(chassis);
    chassis_observer_init(chassis);
}

/* 本周期只进行一次关节映射。恢复阶段先规划参考，在常规控制计算后接管或混合输出。 */
static void chassis_run_cycle(chassis_move_t *chassis, float dt_s)
{
    uart_sample_motion(&chassis->command);
    chassis_observer_update(chassis, dt_s);
    const uint8_t mit_mask = chassis_motor_ready_mask(DM_CONTROL_MIT) & chassis_joint_status.fresh_mask;
    chassis_step(chassis, dt_s, mit_mask, chassis_link_status.fresh);

    chassis_timing_before_send();
    chassis_motor_send(chassis);
    chassis_timing_end();
    chassis_trace_recovery(chassis, mit_mask);
}

/* 每轮先采样，再确定模式与目标，最后计算、映射并分组发送。
 * 实际采样间隔包含通信耗时，因此用相邻循环起始 tick 计算 dt。 */
void chassis_task(void const *pvParameters)
{
    vTaskDelay(CHASSIS_TASK_INIT_TIME);
    chassis_init(&chassis_move);
    chassis_timing_init();
    TickType_t last_tick = xTaskGetTickCount();

    while (1)
    {
        chassis_timing_begin();
        TickType_t now = xTaskGetTickCount();
        chassis_move.cycle_ms = now;
        chassis_control_dt_s = (float)(TickType_t)(now - last_tick) / configTICK_RATE_HZ;
        last_tick = now;

        chassis_run_cycle(&chassis_move, chassis_control_dt_s);
        vTaskDelay(CHASSIS_CONTROL_TIME_MS);
#if INCLUDE_uxTaskGetStackHighWaterMark
        chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}
