#pragma once
#include <stdint.h>
typedef struct { unsigned StdId, IDE, RTR, DLC; } CAN_TxHeaderTypeDef, CAN_RxHeaderTypeDef;
typedef struct { unsigned SlaveStartFilterBank, FilterActivation, FilterMode, FilterScale,
    FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow, FilterBank,
    FilterFIFOAssignment; } CAN_FilterTypeDef;
typedef int CAN_HandleTypeDef;
extern CAN_HandleTypeDef hcan1, hcan2;
enum { HAL_OK = 0, CAN_ID_STD = 0, CAN_RTR_DATA = 0, CAN_RX_FIFO0 = 0, ENABLE = 1,
       CAN_FILTERMODE_IDMASK, CAN_FILTERSCALE_32BIT, CAN_IT_RX_FIFO0_MSG_PENDING };
#define HAL_CAN_ConfigFilter(can, config) ((void)(config))
#define HAL_CAN_Start(can) ((void)(can))
#define HAL_CAN_ActivateNotification(can, mask) ((void)(mask))
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, unsigned, CAN_RxHeaderTypeDef *, uint8_t *);
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, CAN_TxHeaderTypeDef *, uint8_t *, uint32_t *);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *);
