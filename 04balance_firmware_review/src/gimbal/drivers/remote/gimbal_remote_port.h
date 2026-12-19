#ifndef GIMBAL_REMOTE_PORT_H
#define GIMBAL_REMOTE_PORT_H

#include "remote_control.h"

/* 通知应用读取刚通过校验的输入。由 USART6 中断同步调用，指针仅在回调期间使用。 */
void gimbal_remote_on_frame(const remote_input_t *sample);

#endif
