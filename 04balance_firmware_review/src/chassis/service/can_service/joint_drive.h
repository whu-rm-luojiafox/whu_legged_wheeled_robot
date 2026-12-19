#ifndef JOINT_DRIVE_H
#define JOINT_DRIVE_H
#include "dm_motor.h"

/* 返回 1 表示进入 CAN 发送邮箱；失败时由调用者决定下一拍动作。 */
uint8_t CAN_clear_dm_error(void);
uint8_t CAN_dm_enable(uint16_t motor_ID);
extern void CAN_dm_disable(uint16_t motor_ID);
uint8_t speed_ctrl(float vel,uint16_t motor_ID);
uint8_t CAN_dm_control_mode(uint16_t motor_ID);
uint8_t CAN_dm_control_mode_pending(uint16_t motor_ID);
void CAN_dm_request_control_mode(uint16_t motor_ID, uint8_t mode);
extern void pos_sped_ctrl(float p_des,float v_limit,uint16_t motor_ID);
uint8_t MIT_CtrlMotor(float _pos, float _vel,float _KP, float _KD, float _torq,uint16_t motor_ID);
extern void CAN_dm_save_0_point(uint16_t motor_ID);
void dm_receive_mode_ack(uint8_t id, uint8_t mode);
#endif
