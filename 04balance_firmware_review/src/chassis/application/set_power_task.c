#include "set_power_task.h"
#include "cmsis_os.h"
#include "main.h"
void send_setpower_task(void const *pvParamters)
{
    // TickType_t xStartTime;
    // TickType_t xExecutionTime;
    // const TickType_t xDekay =pdMS_TO_TICKS(100);
    // while(1)
    // {
    //     xStartTime = xTaskGetTickCount();
    //     CAN_Send_Setpower(6000);
    //     xExecutionTime = xTaskGetTickCount() - xStartTime;
    //     if(xExecutionTime < xDekay)
    //     {
    //         vTaskDelay(xDekay - xExecutionTime);
    //     }

    // }
}
