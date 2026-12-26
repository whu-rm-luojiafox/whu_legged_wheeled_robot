#ifndef CHASSIS_DIAGNOSTICS_H
#define CHASSIS_DIAGNOSTICS_H

#include "chassis_fwd.h"

typedef struct
{
    uint32_t samples, period_us, min_us, max_us, over_budget;
    uint32_t compute_us, max_compute_us, send_us, max_send_us;
    uint32_t histogram[6]; /* 周期上界依次为 3、4、5、6、10 ms，末桶为更长周期 */
    uint32_t over_run, longest_over_run;
    uint8_t clock_enabled;
} chassis_timing_t;
extern volatile chassis_timing_t chassis_timing;

#define CHASSIS_TRACE_CAPACITY 512u
typedef struct
{
    uint32_t ms, rejected;
    float length_m[2], reference_m[2], angle_rad[2], request_nm[4];
    uint8_t stage, mit_mask, fresh_mask, speed_mode;
    uint8_t pending_mask, speed_mask, state[4];
    float feedback_nm[4];
} recovery_sample_t;

typedef struct
{
    uint32_t next, count;
    recovery_sample_t samples[CHASSIS_TRACE_CAPACITY];
} chassis_startup_trace_t;
extern volatile chassis_startup_trace_t chassis_startup_trace;

/* 仅记录普通行驶和故障边沿。固定布局供 tools/chassis/motion_csv.py 读取。 */
#define MOTION_TRACE_CAPACITY 160u
typedef struct
{
    uint32_t ms, period_us, can_rejected;
    float vx, vy, wz, speed_ref, yaw_rate_ref, speed, position_error;
    float pitch, roll, yaw_rate, wheel_speed[2], length[2], support[2];
    float balance_nm[2], motion_nm[2], output_nm[2];
    float radial_error_n[2];
    int16_t current[2];
    uint16_t drive_states;
    uint8_t ground_mask, mode;
    uint8_t faults, fresh_mask, mit_mask, wheel_limit_mask;
    uint8_t flags, collision, speed_owner, motion_link;
} motion_sample_t;
typedef struct
{
    uint32_t next, count, freeze;
    motion_sample_t samples[MOTION_TRACE_CAPACITY];
} chassis_motion_trace_t;
extern volatile chassis_motion_trace_t chassis_motion_trace;

void chassis_timing_init(void);
void chassis_timing_begin(void);
void chassis_timing_before_send(void);
void chassis_diagnostics_finish(const chassis_move_t *chassis, uint8_t mit_mask);

#endif
