//
// Created by LEGION on 2026/11/10.
//

#ifndef MANUAL_CAR_STM32_WHEEL_H
#define MANUAL_CAR_STM32_WHEEL_H

#include "main.h"

/* wheel() 的状态值 */
#define WHEEL_STOP      0u  /* 停止   */
#define WHEEL_FORWARD   1u  /* 前进   */
#define WHEEL_BACKWARD  2u  /* 后退   */
#define WHEEL_LEFT      3u  /* 左转(原地) */
#define WHEEL_RIGHT     4u  /* 右转(原地) */

void wheel_init(void);
void wheel(uint8_t state);
void wheel_tick(void);

#endif //MANUAL_CAR_STM32_WHEEL_H
