#include "chassis_task.h"
#include "chassis_config.h"
#include "chassis_observer.h"
#include "chassis_mode.h"
#include "chassis_motion.h"
#include "chassis_control.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_power.h"
#include "motor_cmd.h"
#include "uart_receive.h"
#include "FreeRTOS.h"
#include "task.h"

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
        /* 摆腿只施加角向力矩，径向交给弹簧；在动作开始前选定 MIT。 */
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
    chassis_observer_update(chassis, dt_s);
    chassis_mode_update(chassis);
    chassis_motion_update(chassis, dt_s);
    chassis_mode_set_targets(chassis);
    chassis_climb_update(chassis);

    chassis_recovery_update(chassis, dt_s);
    chassis_control_calculate(chassis, dt_s);
    chassis_recovery_apply(chassis);
    chassis_control_map(chassis, dt_s);

    chassis_power_limit(chassis);
    chassis_motor_send(chassis);
}

/* 每轮先采样，再确定模式与目标，最后计算、限功率并发送。
 * 实际采样间隔包含通信耗时，因此用相邻循环起始 tick 计算 dt。 */
void chassis_task(void const *pvParameters)
{
    vTaskDelay(CHASSIS_TASK_INIT_TIME);
    chassis_init(&chassis_move);
    TickType_t last_tick = xTaskGetTickCount();

    while (1)
    {
        TickType_t now = xTaskGetTickCount();
        chassis_control_dt_s = (float)(TickType_t)(now - last_tick) / configTICK_RATE_HZ;
        last_tick = now;

        chassis_run_cycle(&chassis_move, chassis_control_dt_s);
        vTaskDelay(CHASSIS_CONTROL_TIME_MS);
#if INCLUDE_uxTaskGetStackHighWaterMark
        chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}
