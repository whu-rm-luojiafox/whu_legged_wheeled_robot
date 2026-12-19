#include "imu_acquisition.h"
#include "bmi088_driver.h"
#include "ist8310_driver.h"
#include "bsp_spi.h"
#include "bmi088_port.h"
#include "detect_task.h"
#include "cmsis_os.h"
#include "main.h"
#include <string.h>

enum { GYRO = 1, ACCEL = 2, TEMPERATURE = 4 };
static TaskHandle_t volatile owner;
static volatile uint8_t pending, active, completed;
static volatile uint32_t gyro_sample_ms, accel_sample_ms;
static volatile uint8_t gyro_seen, accel_seen;

static uint8_t gyro_tx[] = {0x82, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static uint8_t accel_tx[] = {0x92, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
static uint8_t temp_tx[] = {0xa2, 0xff, 0xff, 0xff};
static uint8_t gyro_rx[sizeof gyro_tx], accel_rx[sizeof accel_tx], temp_rx[sizeof temp_tx];

typedef struct
{
    uint8_t gyro[6], accel[6], temp[2];
} imu_raw_t;
static imu_raw_t ready;

_Static_assert(sizeof gyro_rx >= 1 + sizeof ready.gyro, "gyro DMA payload");
_Static_assert(sizeof accel_rx >= 2 + sizeof ready.accel, "accel DMA payload");
_Static_assert(sizeof temp_rx >= 2 + sizeof ready.temp, "temperature DMA payload");

void imu_sample_init(imu_sample_t *sample)
{
    while (BMI088_init())
        osDelay(100);
    while (ist8310_init())
        osDelay(100);
    BMI088_read(sample->gyro, sample->accel, &sample->temperature);
    ist8310_read_mag(sample->mag);
}

void imu_sampling_start(void)
{
    bsp_spi1_prepare_imu(gyro_tx, gyro_rx, sizeof gyro_tx);
    owner = xTaskGetHandle(pcTaskGetName(NULL));
}

uint8_t imu_sampling_fresh(uint32_t max_age_ms)
{
    const uint32_t gyro_ms = gyro_sample_ms;
    const uint32_t accel_ms = accel_sample_ms;
    const uint32_t now = HAL_GetTick();
    return gyro_seen && accel_seen && now - gyro_ms <= max_age_ms && now - accel_ms <= max_age_ms;
}

uint8_t imu_wait_sample(imu_sample_t *sample)
{
    /* 连续唤醒可能合并，消费最近一次完整的 DMA 结果。 */
    uint8_t mask;
    imu_raw_t raw;
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        taskENTER_CRITICAL();
        mask = completed;
        if (mask & GYRO)
        {
            raw = ready;
            completed = 0;
        }
        taskEXIT_CRITICAL();
        /* 采样和唤醒间若又完成一次 DMA，下一次通知可能已无新陀螺仪样本。 */
        if (mask & GYRO)
            break;
    }
    BMI088_gyro_read_over(raw.gyro, sample->gyro);
    gyro_sample_ms = HAL_GetTick();
    gyro_seen = 1;
    if (mask & ACCEL)
    {
        BMI088_accel_read_over(raw.accel, sample->accel);
        accel_sample_ms = HAL_GetTick();
        accel_seen = 1;
    }
    if (mask & TEMPERATURE)
        BMI088_temperature_read_over(raw.temp, &sample->temperature);
    return (mask & TEMPERATURE) != 0;
}

/* DRDY 和 DMA2 Stream2 的抢占优先级均为 5，沿用陀螺仪优先的调度顺序。 */
static void start_next(void)
{
    if (!owner || active || !pending || bsp_spi1_dma_busy())
        return;
    active = (pending & GYRO) ? GYRO : (pending & ACCEL) ? ACCEL : TEMPERATURE;
    pending &= (uint8_t)~active;
    if (active == GYRO)
    {
        BMI088_GYRO_NS_L();
        bsp_spi1_dma_start(gyro_tx, gyro_rx, sizeof gyro_tx);
    }
    else
    {
        BMI088_ACCEL_NS_L();
        if (active == ACCEL)
            bsp_spi1_dma_start(accel_tx, accel_rx, sizeof accel_tx);
        else
            bsp_spi1_dma_start(temp_tx, temp_rx, sizeof temp_tx);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == INT1_ACCEL_Pin)
    {
        detect_hook(BOARD_ACCEL_TOE);
        pending |= ACCEL | TEMPERATURE;
        start_next();
    }
    else if (pin == INT1_GYRO_Pin)
    {
        detect_hook(BOARD_GYRO_TOE);
        pending |= GYRO;
        start_next();
    }
    else if (pin == DRDY_IST8310_Pin)
        detect_hook(BOARD_MAG_TOE);
    else if (pin == GPIO_PIN_0 && owner && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        BaseType_t wake = pdFALSE;
        vTaskNotifyGiveFromISR(owner, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

void DMA2_Stream2_IRQHandler(void)
{
    if (!bsp_spi1_take_completion() || !active)
        return;
    const uint8_t channel = active;
    if (channel == GYRO)
    {
        BMI088_GYRO_NS_H();
        memcpy(ready.gyro, gyro_rx + 1, sizeof ready.gyro);
    }
    else
    {
        BMI088_ACCEL_NS_H();
        if (channel == ACCEL)
            memcpy(ready.accel, accel_rx + 2, sizeof ready.accel);
        else
            memcpy(ready.temp, temp_rx + 2, sizeof ready.temp);
    }
    completed |= channel;
    active = 0;
    start_next();
    if (channel == GYRO)
        __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);
}
