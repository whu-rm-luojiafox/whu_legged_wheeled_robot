#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "firmware_types.h"

typedef enum { BSP_CAN1, BSP_CAN2 } bsp_can_bus_t;

typedef struct
{
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
} bsp_can_frame_t;

void can_filter_init(void);
/* 仅任务调用，非阻塞。返回 1 仅表示已提交到发送邮箱。 */
uint8_t bsp_can_send(bsp_can_bus_t bus, const bsp_can_frame_t *frame);
/* 每块板实现一次。在中断中接收标准数据帧，不得保留 frame 指针。 */
void board_can_receive(bsp_can_bus_t bus, const bsp_can_frame_t *frame);
#endif
