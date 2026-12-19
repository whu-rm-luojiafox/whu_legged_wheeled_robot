#pragma once
#include <stdint.h>
#include <assert.h>

extern uint32_t mock_ms, locks, notifications;

#define taskENTER_CRITICAL() (++locks)
#define taskEXIT_CRITICAL() do { assert(locks); --locks; } while (0)
