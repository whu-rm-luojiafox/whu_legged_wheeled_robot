#include "gimbal_mode.h"
#include "gimbal_config.h"
#include <assert.h>
#include <stdio.h>

static gimbal_motor_mode_e step(gimbal_mode_state_t *state, gimbal_motor_mode_e current,
                                gimbal_motor_mode_e last, float angle, uint8_t mode_switch,
                                uint8_t pause, uint8_t enabled, uint8_t error)
{
    return gimbal_mode_update(state, current, last, angle, mode_switch, pause, enabled, error);
}

static void test_mode_state(void)
{
    gimbal_mode_state_t a, b;
    gimbal_mode_state_reset(&a);
    gimbal_mode_state_reset(&b);
    assert(a.init_time == 0u && a.init_stop_time == 0u);

    assert(step(&a, GIMBAL_MOTOR_OFF, GIMBAL_MOTOR_OFF, 0.0f, 1u, 0u, 1u, 0u) == GIMBAL_INIT);
    assert(a.init_time == 0u && b.init_time == 0u);

    for (unsigned i = 0; i < GIMBAL_INIT_STOP_TIME - 1u; ++i)
        assert(step(&a, GIMBAL_INIT, GIMBAL_INIT, 0.0f, 1u, 0u, 1u, 0u) == GIMBAL_INIT);
    assert(a.init_stop_time == GIMBAL_INIT_STOP_TIME - 1u);
    assert(step(&a, GIMBAL_INIT, GIMBAL_INIT, 0.0f, 1u, 0u, 1u, 0u) == GIMBAL_MOTOR_GYRO);
    assert(a.init_time == 0u && a.init_stop_time == 0u);
    assert(b.init_stop_time == 0u);

    assert(step(&a, GIMBAL_MOTOR_GYRO, GIMBAL_MOTOR_GYRO, 0.0f, 1u, 0u, 0u, 0u) ==
           GIMBAL_MOTOR_OFF);
    assert(step(&a, GIMBAL_MOTOR_GYRO, GIMBAL_MOTOR_GYRO, 0.0f, 1u, 0u, 1u, 1u) ==
           GIMBAL_MOTOR_OFF);
    assert(step(&a, GIMBAL_MOTOR_OFF, GIMBAL_MOTOR_OFF, 0.0f, 1u, 0u, 1u, 0u) ==
           GIMBAL_INIT);

    /* 初始化超时后退出，确保没有借用另一实例或上一拍的计时。 */
    for (unsigned i = 0; i < GIMBAL_INIT_TIME; ++i)
    {
        const gimbal_motor_mode_e next =
            step(&b, GIMBAL_INIT, GIMBAL_INIT, 5.0f, 1u, 0u, 1u, 0u);
        assert(i + 1u == GIMBAL_INIT_TIME ? next == GIMBAL_MOTOR_GYRO : next == GIMBAL_INIT);
    }
    assert(b.init_time == 0u && b.init_stop_time == 0u);
    gimbal_mode_state_reset(&b);
    assert(a.init_time == 0u && b.init_time == 0u);

    puts("PASS gimbal mode timers, timeout, fault fallback and independent reset");
}

int main(void)
{
    test_mode_state();
}
