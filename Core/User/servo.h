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
#define SERVO_INIT_ANGLE_PULSE 1510      /* 放下位置 */
#define SERVO_LIFT_UP_ANGLE_PULSE 2300   /* 抬起位置 */

/* F 键：抬起到位后保持多久自动放下（ms），按需修改 */
#define SERVO_LIFT_HOLD_MS 270u
/* F 键：按下时已是抬起状态，先放下并等舵机走到位的时间（ms） */
#define SERVO_PRE_DOWN_MS 270u

/* K 键：连续升降。上位脉宽、上位保持时间、下位保持时间（ms），按需修改 */
#define SERVO_K_UP_ANGLE_PULSE 1800u
#define SERVO_K_UP_MS 200u
#define SERVO_K_DOWN_MS 200u

void servo_init(void);
/* E 键：抬起 / 放下切换一次，并取消 F/K 键还没走完的自动流程 */
void servo_toggle(void);
/* F 键 / L-R 序列：铲抬起 -> 保持 SERVO_LIFT_HOLD_MS -> 自动放下；
 * 若发指令时已抬起，先放下 SERVO_PRE_DOWN_MS 再执行上述流程。
 * 前进和停车由 main.c 的自动序列负责，这里只管铲。 */
void servo_lift_cycle_start(void);
/* 铲的一次"抬起 -> 保持 -> 放下"是否还在进行（main.c 的 F 序列用它等铲结束） */
uint8_t servo_lift_cycle_busy(void);
/* 铲当前是否停在抬起位置（main.c 的 F 序列据此决定要不要先放下） */
uint8_t servo_lift_is_up(void);
/* 直接命令铲放下，并结束一切自动流程 */
void servo_lift_down(void);
/* K 键：连续升降开 / 关；开启期间收到其它舵机指令会自动关闭、以新指令为准 */
void servo_k_toggle(void);
/* 主循环里持续调用，负责 F/K 键的定时流程 */
void servo_poll(void);

#endif //MANUAL_CAR_STM32_SERVO_H