#include "can_service.h"
#include "can_tx.h"
#include "joint_drive.h"
#include "dji_motor.h"
#include "supercap.h"
#include "detect_task.h"
#include "cmsis_os.h"
#include "main.h"

volatile chassis_can_stats_t chassis_can_stats;
static motor_measure_t motor_chassis[DJI_SLOTS];
static dm_motor_measure_t dm_motor[4];
super_power_receive_t super_power_data;

uint8_t chassis_can_send(bsp_can_bus_t bus, const bsp_can_frame_t *frame)
{
    if (!frame || (bus != BSP_CAN1 && bus != BSP_CAN2))
        return 0;
    if (bsp_can_send(bus, frame))
        return 1;
    ++chassis_can_stats.tx_rejected[bus];
    chassis_can_stats.last_rejected_id[bus] = frame->id;
    if (bus == JOINT_BUS)
    {
        const uint16_t id = frame->id == 0x7ff ? frame->data[0] : (frame->id & 0x1ffu);
        if (id >= 1 && id <= 4)
            ++chassis_can_stats.joint_rejected[id - 1];
    }
    return 0;
}

/* 单次临界区内只取测量值、序号与对应时间。解算和新鲜度判断留在外面。 */
void chassis_motor_snapshot(motor_feedback_t *out)
{
    taskENTER_CRITICAL();
    for (unsigned i = 0; i < 4; ++i)
    {
        const dm_motor_measure_t *src = &dm_motor[i];
        out->joint[i] = (joint_feedback_t){src->pos, src->vel, src->torque,
            chassis_can_stats.joint_sequence[i], chassis_can_stats.joint_rx_ms[i], src->state};
    }
    for (unsigned i = 0; i < 2; ++i)
    {
        const motor_measure_t *src = &motor_chassis[i];
        out->wheel[i] = (wheel_feedback_t){src->speed_rpm, src->given_current, src->last_update_time};
    }
    const motor_measure_t *yaw = get_yaw_gimbal_motor_measure_point();
    out->yaw_deg = yaw->angle;
    out->yaw_tick = yaw->last_update_time;
    taskEXIT_CRITICAL();
    out->now_ms = HAL_GetTick();
    out->now_tick = xTaskGetTickCount();
}

static void receive_dji(const bsp_can_frame_t *frame)
{
    uint8_t slot;
    dji_feedback_t sample;
    if (!dji_decode(frame->id, frame->data, frame->len, &slot, &sample))
        return;
    motor_measure_t *motor = &motor_chassis[slot];
    motor->last_ecd = motor->ecd;
    motor->ecd = sample.ecd;
    motor->speed_rpm = sample.speed_rpm;
    motor->given_current = sample.given_current;
    motor->temperate = sample.temperature;
    const int delta = motor->ecd - motor->last_ecd;
    if (delta > 4096)
        --motor->ecd_count;
    else if (delta < -4096)
        ++motor->ecd_count;
    motor->angle = motor->ecd_count * 360.0f + motor->ecd * 360.0f / 8192.0f;
    if (frame->id == CAN_TRIGGER_MOTOR_ID)
        detect_hook(TRIGGER_MOTOR_TOE);
    else if (frame->id <= CAN_3508_M3_ID)
        detect_hook(CHASSIS_MOTOR1_TOE + slot);
    motor->last_update_time = xTaskGetTickCountFromISR();
}

void board_can_receive(bsp_can_bus_t bus, const bsp_can_frame_t *frame)
{
    const uint16_t id = frame->id;
    if (bus == JOINT_BUS && dm_mode_ack(id, CAN_DM_MOTOR_ID1, frame->data, frame->len))
    {
        dm_receive_mode_ack(frame->data[0], frame->data[4]);
        return;
    }
    if (bus == JOINT_BUS && id >= CAN_DM_MOTOR_ID1 && id <= CAN_DM_MOTOR_ID4)
    {
        const unsigned i = id - CAN_DM_MOTOR_ID1;
        if (!dm_decode_feedback(frame->data, frame->len, &dm_motor[i]))
        {
            ++chassis_can_stats.malformed_joint_frames;
            return;
        }
        chassis_can_stats.joint_rx_ms[i] = HAL_GetTick();
        ++chassis_can_stats.joint_sequence[i];
    }
    else if (bus == AUX_BUS && id == CAN_SuperPower_ID)
        supercap_decode(frame->data, frame->len, &super_power_data);
    else if ((bus == AUX_BUS && id >= CAN_3508_M1_ID && id <= CAN_3508_M3_ID) ||
             (bus == WHEEL_BUS && (id == CAN_3508_M1_ID || id == CAN_3508_M2_ID ||
                                   id == CAN_YAW_MOTOR_ID || id == CAN_TRIGGER_MOTOR_ID)))
        receive_dji(frame);
}

void CAN_cmd_chassis_reset_ID(void)
{
    const bsp_can_frame_t frame = {.id = 0x700, .len = 8};
    chassis_can_send(LINK_BUS, &frame);
}

static void send_currents(uint16_t id, int16_t a, int16_t b, int16_t c, int16_t d)
{
    bsp_can_frame_t frame = {.id = id, .len = 8};
    dji_pack_currents(frame.data, a, b, c, d);
    chassis_can_send(WHEEL_BUS, &frame);
}

void CAN_cmd_chassis(int16_t a, int16_t b, int16_t c, int16_t d)
{
    send_currents(CAN_CHASSIS_ALL_ID, a, b, c, d);
}

void CAN_cmd_gimbal(int16_t a, int16_t b, int16_t c, int16_t d)
{
    send_currents(CAN_GIMBAL_ALL_ID, a, b, c, d);
}

void CAN_cmd_referee_data(uint8_t color)
{
    const bsp_can_frame_t frame = {.id = CAN_referee_data, .len = 1, .data = {color}};
    chassis_can_send(LINK_BUS, &frame);
}

void CAN_INIT_STATUS(uint8_t status)
{
    const bsp_can_frame_t frame = {.id = CAN_chassis_gimbal_ID, .len = 1, .data = {status}};
    chassis_can_send(LINK_BUS, &frame);
}

void CAN_SuperPower_Control(super_power_t command)
{
    bsp_can_frame_t frame = {.id = CAN_SUPERCAP_COMMAND_ID, .len = 8};
    supercap_pack(frame.data, &command);
    chassis_can_send(AUX_BUS, &frame);
}

const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
    return &motor_chassis[CAN_YAW_MOTOR_ID - DJI_FIRST_ID];
}

const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &motor_chassis[CAN_PIT_MOTOR_ID - DJI_FIRST_ID];
}

const motor_measure_t *get_trigger_motor_measure_point(void)
{
    return &motor_chassis[CAN_TRIGGER_MOTOR_ID - DJI_FIRST_ID];
}
