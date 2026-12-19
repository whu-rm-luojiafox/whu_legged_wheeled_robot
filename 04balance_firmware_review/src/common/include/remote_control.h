/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       remote_control.h
  * @brief      遥控输入快照与兼容常量。
  * @note       本头文件不包含 BSP、板型或帧长定义；各板接收驱动负责选择具体设备。
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
  *
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H
#include "firmware_types.h"

/* 设备无关的输入容量。缺少的控件由 capabilities、channel_mask 和 switch_mask 表示。 */
#define REMOTE_INPUT_CHANNEL_COUNT 16u
#define REMOTE_INPUT_SWITCH_COUNT 8u

enum
{
    REMOTE_INPUT_CAP_CHANNELS = 1u << 0,
    REMOTE_INPUT_CAP_SWITCHES = 1u << 1,
    REMOTE_INPUT_CAP_MOUSE = 1u << 2,
    REMOTE_INPUT_CAP_KEYBOARD = 1u << 3,
};

#define RC_CH_VALUE_MIN ((uint16_t)364)
#define RC_CH_VALUE_OFFSET ((uint16_t)1024)
#define RC_CH_VALUE_MAX ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP ((uint16_t)1)
#define RC_SW_MID ((uint16_t)3)
#define RC_SW_DOWN ((uint16_t)2)
#define switch_is_down(s) (s == RC_SW_DOWN)
#define switch_is_mid(s) (s == RC_SW_MID)
#define switch_is_up(s) (s == RC_SW_UP)
/* ----------------------- PC Key Definition-------------------------------- */
#define KEY_PRESSED_OFFSET_W ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B ((uint16_t)1 << 15)

/* ----------------------- Data Struct ------------------------------------- */
/* 由接收中断写入、任务读取的完整样本。读取时使用 remote_input_read 复制。 */
typedef struct
{
    struct
    {
        int16_t ch[REMOTE_INPUT_CHANNEL_COUNT];
        uint8_t s[REMOTE_INPUT_SWITCH_COUNT];
    } rc;
    struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
        uint8_t press_m;
    } mouse;
    struct
    {
        uint16_t v;
    } key;

    uint32_t sequence;     /* 每次接受一帧递增。 */
    uint32_t sample_ms;    /* 接收中断记录的时间。 */
    uint16_t channel_mask; /* 位 0..15 表示对应通道是否存在。 */
    uint8_t switch_mask;   /* 位 0..7 表示对应拨杆是否存在。 */
    uint8_t capabilities;  /* REMOTE_INPUT_CAP_*。 */
    uint8_t valid;         /* 本帧是否可用于控制；失联/失控帧为 0。 */
    uint8_t online;        /* 至少接受过一帧。 */
} remote_input_t;

/* 兼容原有名称。字段与 remote_input_t 相同，但不是总线协议布局。 */
typedef remote_input_t RC_ctrl_t;

/* ----------------------- Internal Data ----------------------------------- */
extern void remote_control_init(void);
/* 重新挂接接收 DMA，供掉线/错误恢复使用。 */
extern void remote_control_restart(void);
extern void remote_control_disable(void);
/* 检查当前样本范围并返回 1；异常时保留安全默认值。 */
extern uint8_t remote_control_is_error(void);
/* 在调用方缓冲区取得一份完整输入样本。 */
extern void remote_input_read(remote_input_t *sample);
#endif
