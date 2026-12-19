#ifndef LEGACY_DRIVE_H
#define LEGACY_DRIVE_H
#include "firmware_types.h"

/* -----------------------HT_func------------------------- */
void CAN_HT_CMD( uint8_t id, fp32 f_t );
void CAN_CMD_HT_Enable(uint8_t id, uint8_t unterleib_motor_send_data[8] );
void Joint_Motor_to_Init_Pos(void);
void HT_Motor_zero_set(void);
void Motor_Zero_CMD_Send(void);
/* -----------------------LK_func------------------------ */
extern void CAN_read_lkmotor_state(void);
extern void CAN_LK_START_control(uint16_t id);
extern void CAN_LK_CLOSE_control(uint16_t id);
extern void CAN_LK_POSITION_Control(int32_t angleControl);
extern void CAN_LK_SPEED_Control(int16_t iqControl,int32_t speedControl);
extern void CAN_LK_Torque_Control(uint16_t id,int16_t iqControl);
void CAN_LK_Boradcast_Control(int16_t iqControl_1,int16_t iqControl_2,int16_t iqControl_3,int16_t iqControl_4);
#endif
