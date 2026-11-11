//
// Created by LEGION on 2026/11/10.
//

#ifndef MANUAL_CAR_STM32_SERVO_H
#define MANUAL_CAR_STM32_SERVO_H

#include "main.h"
#include "tim.h"

enum
{
    SERVO_LIFT_DOWN = 0,
    SERVO_LIFT_UP = 1,
};

/* 舵机脉宽，单位 TIM1 计数（预分频后 1 计数 = 1us，周期 20ms） */
#define SERVO_INIT_ANGLE_PULSE 1850      /* 放下位置 */
#define SERVO_LIFT_UP_ANGLE_PULSE 2500   /* 抬起位置 */

/* F 键：抬起到位后保持多久自动放下（ms），按需修改 */
#define SERVO_LIFT_HOLD_MS 400u
/* F 键：按下时已是抬起状态，先放下并等舵机走到位的时间（ms） */
#define SERVO_PRE_DOWN_MS 400u

void servo_init(void);
/* E 键：抬起 / 放下切换一次，并取消 F 键还没走完的自动流程 */
void servo_toggle(void);
/* F 键：抬起 -> 保持 SERVO_LIFT_HOLD_MS -> 自动放下；
 * 若按下时已抬起，先放下 SERVO_PRE_DOWN_MS 再执行上述流程 */
void servo_lift_cycle_start(void);
/* 主循环里持续调用，负责到时间自动放下 */
void servo_poll(void);

#endif //MANUAL_CAR_STM32_SERVO_H