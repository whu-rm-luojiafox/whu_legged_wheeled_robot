#include "joint_drive.h"
#include "can_tx.h"
#include "cmsis_os.h"
#include <string.h>

/* Existing startup enables MIT. Only acknowledged writes change this cache. */
static volatile uint8_t dm_control_modes[4] = {DM_CONTROL_MIT, DM_CONTROL_MIT, DM_CONTROL_MIT,
                                               DM_CONTROL_MIT};
static volatile uint8_t dm_requested_modes[4];
static TickType_t dm_mode_request_ticks[4];

void dm_receive_mode_ack(uint8_t id, uint8_t mode)
{
    if (id < 1 || id > 4)
        return;
    dm_control_modes[id - 1] = mode;
    if (dm_requested_modes[id - 1] == mode)
        dm_requested_modes[id - 1] = 0;
}

uint8_t CAN_clear_dm_error(void)
{
    const bsp_can_frame_t frame = {.id = CAN_DM_CLEAR_ERROR_ID, .len = 8, .data = {6, 0, 0x55, 0x3c}};
    return chassis_can_send(JOINT_BUS, &frame);
}

static uint8_t send_special(uint16_t id, uint8_t opcode)
{
    const bsp_can_frame_t frame = {.id = id, .len = 8,
        .data = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, opcode}};
    return chassis_can_send(JOINT_BUS, &frame);
}

uint8_t CAN_dm_enable(uint16_t id) { return send_special(id, 0xfc); }
void CAN_dm_disable(uint16_t id) { send_special(id, 0xfd); }
void CAN_dm_save_0_point(uint16_t id) { send_special(id, 0xfe); }

void pos_sped_ctrl(float position, float limit, uint16_t id)
{
    bsp_can_frame_t frame = {.id = id + 0x100, .len = 8};
    memcpy(frame.data, &position, 4);
    memcpy(frame.data + 4, &limit, 4);
    chassis_can_send(JOINT_BUS, &frame);
}

uint8_t CAN_dm_control_mode(uint16_t motor_ID)
{
    return motor_ID >= 1u && motor_ID <= 4u ? dm_control_modes[motor_ID - 1u] : 0u;
}

uint8_t CAN_dm_control_mode_pending(uint16_t motor_ID)
{
    return motor_ID >= 1u && motor_ID <= 4u ? dm_requested_modes[motor_ID - 1u] : 0u;
}

void CAN_dm_request_control_mode(uint16_t motor_ID, uint8_t mode)
{
    if (motor_ID < 1u || motor_ID > 4u || (mode != DM_CONTROL_MIT && mode != DM_CONTROL_SPEED))
        return;
    const unsigned index = motor_ID - 1u;
    const TickType_t now = xTaskGetTickCount();
    if (dm_requested_modes[index] == mode &&
        (TickType_t)(now - dm_mode_request_ticks[index]) < pdMS_TO_TICKS(20))
        return;

    /* Volatile CTRL_MODE (0x0A), uint32 little endian; never store to flash. */
    const bsp_can_frame_t frame = {.id = 0x7ff, .len = 8,
        .data = {(uint8_t)motor_ID, 0, 0x55, 0x0a, mode, 0, 0, 0}};
    dm_requested_modes[index] = mode;
    if (chassis_can_send(JOINT_BUS, &frame))
        dm_mode_request_ticks[index] = now;
    else
        dm_requested_modes[index] = 0u;
}

uint8_t speed_ctrl(float vel, uint16_t id)
{
    bsp_can_frame_t frame = {.id = id + 0x200, .len = 4};
    memcpy(frame.data, &vel, 4);
    return chassis_can_send(JOINT_BUS, &frame);
}

uint8_t MIT_CtrlMotor(float pos, float vel, float kp, float kd, float torque, uint16_t id)
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    dm_pack_mit(frame.data, pos, vel, kp, kd, torque);
    return chassis_can_send(JOINT_BUS, &frame);
}
