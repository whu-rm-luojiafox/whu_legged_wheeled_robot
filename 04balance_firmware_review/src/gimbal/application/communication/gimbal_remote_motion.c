#include "gimbal_remote_motion.h"
#include "gimbal_remote_port.h"
#include "detect_task.h"
#include "gimbal_config.h"
#include "cmsis_os.h"
#include "main.h"

#define MOTION_CHANNEL_LIMIT 700

static volatile gimbal_motion_input_t remote_motion;

gimbal_motion_input_t gimbal_remote_motion_sample(void)
{
    /* USART6 与 FreeRTOS 临界区的屏蔽优先级均为 5。 */
    taskENTER_CRITICAL();
    const gimbal_motion_input_t sample = remote_motion;
    taskEXIT_CRITICAL();
    return sample;
}

void gimbal_remote_snapshot(gimbal_remote_snapshot_t *snapshot)
{
    if (snapshot == 0)
        return;

    /* 接收回调先写 rc_ctrl，再更新 remote_motion；必须在同一个临界区读取两者。 */
    taskENTER_CRITICAL();
    remote_input_read(&snapshot->input);
    snapshot->motion = remote_motion;
    taskEXIT_CRITICAL();
}

static uint8_t motion_channel_in_range(int16_t channel, int16_t limit)
{
    return channel >= -limit && channel <= limit;
}

/* 仅记录供底盘保护使用的状态。原接收、解码及本机输入路径沿用现有逻辑。 */
static void observe_motion_channels(const remote_input_t *input, uint32_t now_ms)
{
    const int16_t x = input->rc.ch[CHASSIS_X_CHANNEL];
    const int16_t y = input->rc.ch[CHASSIS_Y_CHANNEL];
    const int16_t wz = input->rc.ch[CHASSIS_WZ_CHANNEL];
    const uint16_t required_channels = (uint16_t)((1u << CHASSIS_X_CHANNEL) |
                                                  (1u << CHASSIS_Y_CHANNEL) |
                                                  (1u << CHASSIS_WZ_CHANNEL));
    const uint8_t required_switches = (uint8_t)((1u << GIMBAL_MODE_CHANNEL) |
                                                (1u << GIMBAL_RC_LEFT_BUTTON));
    const uint8_t valid = input->valid &&
                          (input->channel_mask & required_channels) == required_channels &&
                          (input->switch_mask & required_switches) == required_switches &&
                          (uint8_t)input->rc.s[GIMBAL_MODE_CHANNEL] <= 2u &&
                          motion_channel_in_range(x, MOTION_CHANNEL_LIMIT) &&
                          motion_channel_in_range(y, MOTION_CHANNEL_LIMIT) &&
                          motion_channel_in_range(wz, MOTION_CHANNEL_LIMIT);
    const uint16_t motion_keys =
        KEY_PRESSED_OFFSET_W | KEY_PRESSED_OFFSET_S | KEY_PRESSED_OFFSET_A | KEY_PRESSED_OFFSET_D |
        KEY_PRESSED_OFFSET_Q | KEY_PRESSED_OFFSET_E | KEY_PRESSED_OFFSET_CTRL | KEY_PRESSED_OFFSET_G |
        KEY_PRESSED_OFFSET_F | KEY_PRESSED_OFFSET_R | KEY_PRESSED_OFFSET_Z | KEY_PRESSED_OFFSET_X |
        KEY_PRESSED_OFFSET_C;
    const uint16_t keys =
        (input->capabilities & REMOTE_INPUT_CAP_KEYBOARD) != 0u ? input->key.v : 0u;
    const uint8_t neutral = motion_channel_in_range(x, CHASSIS_RC_DEADLINE) &&
                            motion_channel_in_range(y, CHASSIS_RC_DEADLINE) &&
                            motion_channel_in_range(wz, CHASSIS_RC_DEADLINE) &&
                            !input->rc.s[GIMBAL_RC_LEFT_BUTTON] && !(keys & motion_keys);
    remote_motion = gimbal_motion_observe(remote_motion, valid, neutral, now_ms);
}

void gimbal_remote_on_frame(const remote_input_t *sample)
{
    detect_hook(DBUS_TOE);
    observe_motion_channels(sample, HAL_GetTick());
}
