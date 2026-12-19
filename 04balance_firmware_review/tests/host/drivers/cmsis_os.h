#pragma once
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
typedef int BaseType_t;
extern uint32_t mock_ms, locks, notifications;
#define taskENTER_CRITICAL() (++locks)
#define taskEXIT_CRITICAL() do { assert(locks); --locks; } while (0)
#define xTaskGetTickCount() (mock_ms)
#define xTaskGetTickCountFromISR() (mock_ms)
#define pdMS_TO_TICKS(ms) (ms)
#define pcTaskGetName(t) "INS"
#define xTaskGetHandle(t) ((void *)1)
#define xTaskGetSchedulerState() 1
#define taskSCHEDULER_NOT_STARTED 0
#define pdFALSE 0
#define portYIELD_FROM_ISR(wake) ((void)(wake))
#define vTaskNotifyGiveFromISR(task, wake) (++notifications)
#define ulTaskNotifyTake(clear, delay) do { assert(notifications); notifications = 0; } while (0)
void osDelay(unsigned ticks);
