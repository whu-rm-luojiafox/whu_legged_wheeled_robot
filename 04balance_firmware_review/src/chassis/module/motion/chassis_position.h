#ifndef CHASSIS_POSITION_H
#define CHASSIS_POSITION_H

#include <stdint.h>

/* 只管理位置参考，位置/速度误差仍由 LQR 处理，不额外叠加 PID。 */
typedef struct
{
    uint8_t locked;       /* 捕获后固定目标，直到移动指令或控制条件将其释放 */
    uint8_t braking;      /* 松杆后保留有界位置参考，辅助零速反馈制动 */
    float stopped_time_s; /* 实际速度连续低于门限的时长，单位 s */
    float creep_time_s;   /* 门限附近的连续低速时长，超出慢行范围立即重置。 */
    float creep_start_m;  /* 本次连续低速段的起点，锁定时不追着滑行终点走。 */
    float reference_m;    /* 输出给 LQR 的位置目标，单位 m */
    float missing_s;      /* 暂存锁点的时长，缺测时禁止位置反馈 */
} chassis_position_t;

typedef struct
{
    uint8_t allowed; /* 普通平衡或攀爬准备/伸腿，双腿触地、非自救且里程有效 */
    float dt_s;
    float command_speed_m_s;
    float measured_speed_m_s;
    float distance_m;
} chassis_position_input_t;

float chassis_position_speed_request(float command_m_s);
void chassis_position_step(chassis_position_t *state, const chassis_position_input_t *input);

#endif
