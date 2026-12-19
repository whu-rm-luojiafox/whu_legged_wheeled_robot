#include "legacy_drive.h"
#include "can_tx.h"
#include "ht_motor.h"
#include "lk_motor.h"
#include "cmsis_os.h"
#include <string.h>

void CAN_HT_CMD(uint8_t id, fp32 torque)
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    ht_pack_torque(frame.data, torque);
    chassis_can_send(AUX_BUS, &frame);
}

void CAN_CMD_HT_Enable(uint8_t id, uint8_t data[8])
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    memcpy(frame.data, data, 8);
    chassis_can_send(AUX_BUS, &frame);
}

void Joint_Motor_to_Init_Pos(void)
{
    static int Init_Time = 0;
    while (Init_Time < 200)
    {
        CAN_HT_CMD(0x01, 0.8);
        vTaskDelay(2);
        CAN_HT_CMD(0x02, -0.8);
        vTaskDelay(2);
        CAN_HT_CMD(0x03, -0.8);
        vTaskDelay(2);
        CAN_HT_CMD(0x04, 0.8);
        vTaskDelay(2);
        Init_Time++;
    }
}
void HT_Motor_zero_set(void)
{
    uint8_t tx_buff[8];
    for (int i = 0; i < 7; i++)
        tx_buff[i] = 0xFF;
    tx_buff[7] = 0xfc;

    CAN_CMD_HT_Enable(0x01, tx_buff);
    vTaskDelay(50);
    CAN_CMD_HT_Enable(0x02, tx_buff);
    vTaskDelay(50);
    CAN_CMD_HT_Enable(0x03, tx_buff);
    vTaskDelay(50);
    CAN_CMD_HT_Enable(0x04, tx_buff);
    vTaskDelay(50);

    Joint_Motor_to_Init_Pos();
    // Set zero init point
    tx_buff[7] = 0xfe;

    CAN_CMD_HT_Enable(0x01, tx_buff);
    vTaskDelay(50);
    CAN_CMD_HT_Enable(0x02, tx_buff);
    vTaskDelay(50);
    CAN_CMD_HT_Enable(0x03, tx_buff);
    vTaskDelay(50);
    CAN_CMD_HT_Enable(0x04, tx_buff);

    vTaskDelay(50);
}
void Motor_Zero_CMD_Send(void)
{
    CAN_HT_CMD(0x01, 0.0);
    vTaskDelay(1);
    CAN_HT_CMD(0x02, 0.0);
    vTaskDelay(1);
    CAN_HT_CMD(0x03, 0.0);
    vTaskDelay(1);
    CAN_HT_CMD(0x04, 0.0);
    vTaskDelay(1);
}

static void send_lk(uint16_t id, uint8_t opcode, int16_t iq, int32_t value)
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    lk_pack_command(frame.data, opcode, iq, value);
    chassis_can_send(AUX_BUS, &frame);
}

void CAN_LK_START_control(uint16_t id) { send_lk(id, 0x88, 0, 0); }
void CAN_LK_CLOSE_control(uint16_t id) { send_lk(id, 0x80, 0, 0); }
void CAN_read_lkmotor_state(void) { send_lk(CAN_LK_MOTOR_ID1, 0x9c, 0, 0); }
void CAN_LK_POSITION_Control(int32_t angle) { send_lk(CAN_LK_MOTOR_ID1, 0xa3, 0, angle); }
void CAN_LK_SPEED_Control(int16_t iq, int32_t speed) { send_lk(CAN_LK_MOTOR_ID1, 0xa2, iq, speed); }
void CAN_LK_Torque_Control(uint16_t id, int16_t iq) { send_lk(id, 0xa1, iq, 0); }

void CAN_LK_Boradcast_Control(int16_t a, int16_t b, int16_t c, int16_t d)
{
    bsp_can_frame_t frame = {.id = 0x280, .len = 8};
    lk_pack_group(frame.data, a, b, c, d);
    chassis_can_send(WHEEL_BUS, &frame);
}
