#ifndef CHASSIS_RECOVERY_H
#define CHASSIS_RECOVERY_H

#include "chassis_fwd.h"

typedef enum
{
    REC_IDLE,    /* 正常控制 */
    REC_WAIT,    /* 倒地/动作超时，卸力等待恢复键 */
    REC_SWING,   /* 关节驱动器速度环摆腿，按对地角判定到位 */
    REC_RETRACT, /* 保持后摆角缩腿，交接只判断轨迹和腿长 */
    REC_BLEND,   /* 从缩腿控制平滑交给 LQR，同时腿角回站立参考 */
    REC_SYNC     /* 等待四路 MIT 就绪，保留已有状态编号。 */
} chassis_recovery_stage_e;
chassis_recovery_stage_e chassis_recovery_stage(void);

/* 先规划恢复目标，常规控制计算后再混合输出，最后统一执行一次映射。 */
void chassis_recovery_update(chassis_move_t *chassis, float dt_s, uint8_t mit_ready_mask);
void chassis_recovery_apply(chassis_move_t *chassis);
uint8_t chassis_recovery_is_active(void);
float chassis_recovery_balance_scale(void);
float chassis_recovery_joint_torque_limit(void);

#endif
