#include "can.h"
#include "main.h"
#include "bsp_can.h"
#include "dji_motor.h"
#include "detect_task.h"
#include <stdio.h>
#include <string.h>

CAN_HandleTypeDef hcan1, hcan2;
uint32_t mock_ms, locks;
static CAN_HandleTypeDef *tx_bus;
static CAN_RxHeaderTypeDef rx;
static uint8_t bytes[8];
static unsigned rx_failed, tx_failed, tx_calls, hooks, last_hook;
static bsp_can_frame_t tx;

int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, unsigned fifo, CAN_RxHeaderTypeDef *header, uint8_t *data)
{
    assert(can && fifo == 0);
    *header = rx;
    memcpy(data, bytes, 8);
    return rx_failed;
}

int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *header, uint8_t *data, uint32_t *mb)
{
    assert(header->IDE == CAN_ID_STD && header->RTR == CAN_RTR_DATA);
    assert(locks == 1);
    tx_bus = can;
    tx.id = header->StdId;
    tx.len = header->DLC;
    memcpy(tx.data, data, 8);
    ++tx_calls;
    *mb = 1;
    return tx_failed;
}

void detect_hook(uint8_t toe)
{
    ++hooks;
    last_hook = toe;
}

static void receive(CAN_HandleTypeDef *can, unsigned id, unsigned len)
{
    rx.StdId = id;
    rx.DLC = len;
    HAL_CAN_RxFifo0MsgPendingCallback(can);
}

#if defined(ROBOT_BOARD_GIMBAL)
#include "can_receive.h"
static void check_board(void)
{
    bytes[1] = 42;
    bytes[2] = 0xff;
    bytes[3] = 0xfe;
    bytes[5] = 7;
    bytes[6] = 33;
    receive(&hcan1, 0x208, 8);
    const motor_measure_t *right = get_right_friction_motor_measure_point();
    assert(!get_chassis_motor_measure_point(4));
    assert(right->ecd == 42 && right->speed_rpm == -2 && right->given_current == 7);
    assert(right->temperate == 33 && hooks == 0);
    bytes[1] = 43;
    receive(&hcan1, 0x207, 8);
    assert(get_left_friction_motor_measure_point()->ecd == 43 && hooks == 0);
    receive(&hcan1, 0x206, 8);
    assert(last_hook == PITCH_GIMBAL_MOTOR_TOE && hooks == 1);
    receive(&hcan1, 0x205, 8);
    assert(!get_yaw_gimbal_motor_measure_point()->ecd);
    for (unsigned dlc = 0; dlc <= 15; ++dlc)
        if (dlc != 8)
            receive(&hcan1, 0x208, dlc);
    rx.IDE = 1;
    receive(&hcan1, 0x208, 8);
    rx.IDE = 0;
    rx.RTR = 1;
    receive(&hcan1, 0x208, 8);
    rx.RTR = 0;
    rx_failed = 1;
    receive(&hcan1, 0x208, 8);
    rx_failed = 0;
    receive(&hcan2, 0x208, 8);
    assert(right->ecd == 42 && hooks == 1);
    bytes[0] = 1;
    receive(&hcan2, 5, 1);
    bytes[0] = 0;
    receive(&hcan2, 5, 0);
    uint8_t color;
    get_enemy_color(&color);
    assert(color == 1);
    CAN_cmd_gimbal(1, -2, 0x1234, -32768);
    assert(tx_bus == &hcan1 && tx.id == 0x1ff && tx.len == 8);
    puts("PASS: gimbal 0x208, separate slots, health mapping, RX validation and CAN1 TX");
}
#else
#include "can_service.h"
#include "joint_drive.h"
#include "ht_motor.h"
#include "lk_motor.h"
#include "supercap.h"
static void check_board(void)
{
    motor_feedback_t snap;
    mock_ms = 77;
    bytes[3] = 100;
    bytes[5] = 13;
    receive(&hcan2, 0x201, 8);
    bytes[1] = 1;
    receive(&hcan2, 0x205, 8);
    assert(hooks == 1 && last_hook == CHASSIS_MOTOR1_TOE);
    chassis_motor_snapshot(&snap);
    assert(snap.wheel[0].speed_rpm == 100 && snap.wheel[0].current_raw == 13);
    assert(snap.wheel[0].received_tick == 77 && snap.yaw_tick == 77 && snap.yaw_deg > 0 && !locks);
    bytes[3] = 200;
    ++mock_ms;
    receive(&hcan2, 0x201, 8);
    assert(snap.wheel[0].speed_rpm == 100);
    receive(&hcan1, 0x11, 4);
    assert(chassis_can_stats.malformed_joint_frames == 1);
    CAN_dm_request_control_mode(1, DM_CONTROL_SPEED);
    assert(tx_bus == &hcan1 && tx.id == 0x7ff && tx.len == 8);
    assert(!memcmp(tx.data, (uint8_t[]){1,0,0x55,0x0a,3,0,0,0}, 8));
    assert(CAN_dm_control_mode_pending(1) == 3);
    unsigned calls = tx_calls;
    CAN_dm_request_control_mode(1, DM_CONTROL_SPEED);
    assert(tx_calls == calls);
    memcpy(bytes, tx.data, 8);
    receive(&hcan1, 0x11, 8);
    assert(!CAN_dm_control_mode_pending(1) && CAN_dm_control_mode(1) == 3);
    assert(!chassis_can_stats.joint_sequence[0]);
    for (unsigned v = 2046; v <= 2049; ++v)
    {
        bytes[0] = 0x11;
        bytes[3] = v >> 4;
        bytes[4] = v << 4;
        receive(&hcan1, 0x11, 8);
        chassis_motor_snapshot(&snap);
        assert((snap.joint[0].velocity_rad_s == 0) == (v == 2047 || v == 2048));
    }
    assert(snap.joint[0].sequence == 4 && snap.joint[0].received_ms == 78 && !locks);
    assert(snap.wheel[0].speed_rpm == 200 && snap.wheel[0].received_tick == 78);
    assert(speed_ctrl(1.0f, 2) && tx.len == 4 && tx.id == 0x202);
    assert(!memcmp(tx.data, (uint8_t[]){0,0,0x80,0x3f,0,0,0,0}, 8));
    assert(MIT_CtrlMotor(0, 0, 0, 0, 0, 3) && tx.id == 3);
    assert(!memcmp(tx.data, (uint8_t[]){0x7f,0xff,0x7f,0xf0,0,0,7,0xff}, 8));
    ht_pack_torque(bytes, 0);
    assert(!memcmp(bytes, tx.data, 8));
    lk_pack_command(bytes, 0xa2, -2, 0x12345678);
    assert(!memcmp(bytes, (uint8_t[]){0xa2,0,0xfe,0xff,0x78,0x56,0x34,0x12}, 8));
    super_power_receive_t cap = {0};
    assert(!supercap_decode(bytes, 7, &cap) && !cap.statusCode);
    assert(supercap_decode(bytes, 8, &cap) && cap.capEnergy == 0x12);
    tx_failed = 1;
    assert(!CAN_dm_enable(3) && chassis_can_stats.joint_rejected[2] == 1);
    tx_failed = 0;
    CAN_cmd_chassis(1, -2, 0x1234, -32768);
    assert(tx_bus == &hcan2 && tx.id == 0x200 && tx.len == 8);
    puts("PASS: chassis CAN snapshots, mode ACK, joint frames, TX rejection, LK/HT and supercap");
}
#endif

int main(void)
{
    for (unsigned id = 0; id <= 0x7ff; ++id)
    {
        uint8_t slot = 99;
        dji_feedback_t out;
        assert(dji_decode(id, bytes, 8, &slot, &out) == (id >= 0x201 && id <= 0x208));
        assert(slot == 99 || (slot < DJI_SLOTS && slot == id - 0x201));
    }
    assert(!bsp_can_send(BSP_CAN1, &(bsp_can_frame_t){.id = 0x800}));
    assert(!bsp_can_send(BSP_CAN1, &(bsp_can_frame_t){.len = 9}));
    check_board();
    assert(!memcmp(tx.data, (uint8_t[]){0,1,0xff,0xfe,0x12,0x34,0x80,0}, 8));
    return 0;
}
