#include "bsp_can.h"
#include "can.h"
#include "main.h"
#include "cmsis_os.h"

void can_filter_init(void)
{
    /* 两个实例共用滤波器组，首次提交配置前就需要确定分界。 */
    CAN_FilterTypeDef can_filter_st = {.SlaveStartFilterBank = 14};
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    can_filter_st.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}

uint8_t bsp_can_send(bsp_can_bus_t bus, const bsp_can_frame_t *frame)
{
    if ((bus != BSP_CAN1 && bus != BSP_CAN2) || !frame || frame->id > 0x7ffu || frame->len > 8u)
        return 0;
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = frame->id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame->len;
    uint32_t mailbox;
    /* HAL 即使在 DLC < 8 时也读满两个数据寄存器。 */
    bsp_can_frame_t tx = *frame;
    /* 多个任务共用控制器，防止选择邮箱后被另一发送任务抢占。 */
    taskENTER_CRITICAL();
    const uint8_t accepted =
        HAL_CAN_AddTxMessage(bus == BSP_CAN1 ? &hcan1 : &hcan2, &header, tx.data, &mailbox) == HAL_OK;
    taskEXIT_CRITICAL();
    return accepted;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    CAN_RxHeaderTypeDef header;
    bsp_can_frame_t frame;
    if ((can != &hcan1 && can != &hcan2) ||
        HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, frame.data) != HAL_OK ||
        header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC > 8u)
        return;
    frame.id = (uint16_t)header.StdId;
    frame.len = (uint8_t)header.DLC;
    board_can_receive(can == &hcan1 ? BSP_CAN1 : BSP_CAN2, &frame);
}
