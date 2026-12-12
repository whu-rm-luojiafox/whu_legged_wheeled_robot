#include "chassis_step.h"
#include "chassis_types.h"
#include "chassis_mode.h"
#include "chassis_motion.h"
#include "chassis_climb.h"
#include "chassis_recovery.h"
#include "chassis_control.h"

/* 常规目标 → 动作覆盖 → 提交一次 → 计算与交接 → 映射一次。
 * 主机回放与板上每轮使用同一个入口，不在测试里复制调度顺序。 */
void chassis_step(chassis_move_t *chassis, float dt_s, uint8_t mit_mask, uint8_t link_fresh)
{
    chassis->reference = (chassis_reference_t){0};
    chassis_mode_update(chassis, chassis->cycle_ms);
    chassis_motion_update(chassis, dt_s);
    chassis_mode_set_targets(chassis);
    chassis_climb_update(chassis, chassis->cycle_ms);

    chassis_recovery_update(chassis, dt_s, mit_mask);
    chassis_reference_commit(chassis, link_fresh);
    chassis_control_calculate(chassis, dt_s);
    chassis_recovery_apply(chassis);
    chassis_control_map(chassis, dt_s);
}
