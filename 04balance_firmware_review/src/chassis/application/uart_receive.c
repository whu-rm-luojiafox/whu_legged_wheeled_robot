#include "uart_receive.h"
#include "robot_link_rx.h"
#include "usart.h"
#include "cmsis_os.h"
#include "referee.h"
#include <string.h>

static robot_link_rx_t link_rx;
static uint8_t rx_byte;
uart_data_t uart_data;
static volatile uint32_t chassisPacketTickMs = 0u;
static volatile uint8_t chassisPacketSeen = 0u;

shoot_data_t *shoot_data_get;
/*发送数据结构体*/
referee_data_t referee_data;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
        return;

    if (robot_link_rx_push(&link_rx, rx_byte, &uart_data))
    {
        chassisPacketTickMs = HAL_GetTick();
        chassisPacketSeen = 1u;
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void uart_start_task(void const *pvParameters)
{
    referee_data.header.sof1 = ROBOT_LINK_SOF1;
    referee_data.header.sof2 = ROBOT_LINK_SOF2;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    while (1)
    {
        get_shoot_speed(&referee_data.shoot_speed);
        HAL_UART_Transmit(&huart1, (uint8_t *)&referee_data, sizeof(referee_data_t), 100);
        osDelay(100);
    }
}

const chassis_data_t *get_Uart_Chassisdata_point(void)
{
    return &uart_data.receive_chassis_data;
}
