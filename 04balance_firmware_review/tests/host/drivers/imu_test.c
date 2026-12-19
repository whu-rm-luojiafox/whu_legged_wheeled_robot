#include "main.h"
#include "imu_acquisition.h"
#include "detect_task.h"
#include "bsp_spi.h"
#include "bmi088_port.h"
#include "bmi088_driver_internal.h"
#include "ist8310_driver.h"
#include <stdio.h>
#include <string.h>

uint32_t mock_ms, locks, notifications;
static uint8_t *inflight;
static unsigned size, command, cs;
void DMA2_Stream2_IRQHandler(void);

void BMI088_GPIO_init(void) {}
void BMI088_com_init(void) {}
void BMI088_delay_ms(uint16_t ms) {}
void BMI088_delay_us(uint16_t us) {}
uint8_t BMI088_read_write_byte(uint8_t tx) { return 0; }
void BMI088_ACCEL_NS_L(void) { assert(!cs); cs = 1; }
void BMI088_ACCEL_NS_H(void) { assert(cs == 1); cs = 0; }
void BMI088_GYRO_NS_L(void) { assert(!cs); cs = 2; }
void BMI088_GYRO_NS_H(void) { assert(cs == 2); cs = 0; }
uint8_t ist8310_init(void) { return 0; }
void ist8310_read_mag(fp32 mag[3]) {}
void osDelay(unsigned ticks) {}
void detect_hook(uint8_t toe) { assert(toe >= BOARD_GYRO_TOE && toe <= BOARD_MAG_TOE); }
void bsp_spi1_prepare_imu(uint8_t *tx, uint8_t *rx, uint16_t len) { assert(len == 8); }
uint8_t bsp_spi1_dma_busy(void) { return inflight != NULL; }
uint8_t bsp_spi1_take_completion(void)
{
    if (!inflight)
        return 0;
    inflight = NULL;
    return 1;
}
void bsp_spi1_dma_start(uint8_t *tx, uint8_t *rx, uint16_t length)
{
    assert(!inflight && cs);
    command = tx[0];
    inflight = rx;
    size = length;
    memset(rx, 0, size);
}

int main(void)
{
    imu_sample_t sample = {0};
    assert(!imu_sampling_fresh(10));
    imu_sampling_start();
    DMA2_Stream2_IRQHandler();
    HAL_GPIO_EXTI_Callback(INT1_ACCEL_Pin);
    assert(command == 0x92 && size == 9);
    inflight[2] = 9;
    inflight[6] = 0xfe;
    inflight[7] = 0xff;
    HAL_GPIO_EXTI_Callback(INT1_GYRO_Pin);
    assert(command == 0x92);
    DMA2_Stream2_IRQHandler();
    assert(command == 0x82 && size == 8);
    inflight[1] = 12;
    DMA2_Stream2_IRQHandler();
    assert(command == 0xa2 && size == 4 && notifications == 1);
    inflight[2] = 1;
    DMA2_Stream2_IRQHandler();
    assert(!cs && !inflight);
    HAL_GPIO_EXTI_Callback(INT1_ACCEL_Pin);
    assert(command == 0x92);
    mock_ms = 0xfffffffeu;
    assert(imu_wait_sample(&sample));
    assert(!locks && sample.gyro[0] == 12 * BMI088_GYRO_2000_SEN);
    assert(sample.accel[0] == 9 * BMI088_ACCEL_3G_SEN && sample.accel[2] == -2 * BMI088_ACCEL_3G_SEN);
    assert(sample.temperature == 24 && imu_sampling_fresh(0));
    mock_ms = 3;
    assert(imu_sampling_fresh(5) && !imu_sampling_fresh(4));
    DMA2_Stream2_IRQHandler();
    DMA2_Stream2_IRQHandler();
    for (unsigned i = 1; i <= 2; ++i)
    {
        HAL_GPIO_EXTI_Callback(INT1_GYRO_Pin);
        inflight[1] = i;
        DMA2_Stream2_IRQHandler();
    }
    assert(notifications == 2);
    assert(imu_wait_sample(&sample) && sample.gyro[0] == 2 * BMI088_GYRO_2000_SEN);
    mock_ms += 10;
    HAL_GPIO_EXTI_Callback(INT1_GYRO_Pin);
    DMA2_Stream2_IRQHandler();
    assert(!imu_wait_sample(&sample) && !imu_sampling_fresh(9));
    puts("PASS: IMU DMA priority, preserved samples, coalesced interrupts, temperature and tick wrap");
    return 0;
}
