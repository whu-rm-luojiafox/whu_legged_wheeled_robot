#ifndef CAN_SERVICE_H
#define CAN_SERVICE_H

#include "firmware_types.h"
#include "motor_protocol.h"
#include "super_power_protocol.h"
#include "motor_feedback.h"

extern void CAN_cmd_chassis_reset_ID(void);
extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
extern void CAN_cmd_gimbal(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
extern void CAN_cmd_referee_data(uint8_t color);
extern void CAN_INIT_STATUS(uint8_t status);
/* 计数仅表示 HAL 接收入队请求的结果，不代表驱动器已执行。 */
typedef struct
{
    uint32_t tx_rejected[2], last_rejected_id[2], malformed_joint_frames;
    uint32_t joint_sequence[4], joint_rx_ms[4], joint_rejected[4];
} chassis_can_stats_t;
extern volatile chassis_can_stats_t chassis_can_stats;
void chassis_motor_snapshot(motor_feedback_t *out);
void CAN_SuperPower_Control(super_power_t command);
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void);
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void);
const motor_measure_t *get_trigger_motor_measure_point(void);
#endif
