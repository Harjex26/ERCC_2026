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

/* 铲用的是连续旋转速度舵机：脉宽 500~2500（TIM1 计数，1 计数 = 1us），
 * 1500 = 速度为零，>1500 抬起，<1500 放下。
 * 舵机没有位置反馈，铲的位置全靠"朝某个方向转了多少时间"决定，
 * 所以抬起、放下两个方向的满行程时间必须分别实测校准。 */
#define SERVO_STOP_PULSE        1500u   /* 速度为零 */
#define SERVO_UP_SPEED_PULSE    2500u   /* 抬起方向速度，可用 1600~2500 之间的值降速 */
#define SERVO_DOWN_SPEED_PULSE  500u    /* 放下方向速度，可用 1400~500 之间的值降速 */
#define SERVO_UP_TRAVEL_MS      120u    /* 从最低转到最高所需时间（ms），实测校准 */
#define SERVO_DOWN_TRAVEL_MS    125u    /* 从最高转回最低所需时间（ms），实测校准；
                                         * 放铲角度偏大就调小，偏小就调大 */

/* K 键：连续升降时每次抬起 / 放下的转动时长（ms），默认取满行程时间的一半，
 * 即 K 只在行程的一半范围内来回；超过剩余行程会自动截断 */
#define SERVO_K_UP_TRAVEL_MS    60u
#define SERVO_K_DOWN_TRAVEL_MS  62u

/* F 键：铲抬到顶后保持多久自动放下（ms），按需修改 */
#define SERVO_LIFT_HOLD_MS 270u

/* K 键：连续升降，抬到顶 / 放到底后各停留多久（ms），按需修改 */
#define SERVO_K_UP_MS 100u
#define SERVO_K_DOWN_MS 100u

void servo_init(void);
/* E 键：抬起 / 放下切换一次，并取消 F/K 键还没走完的自动流程 */
void servo_toggle(void);
/* F 键 / L-R 序列：铲抬起 -> 保持 SERVO_LIFT_HOLD_MS -> 自动放下；
 * 若发指令时已抬起，先放下再执行上述流程。
 * 前进和停车由 main.c 的自动序列负责，这里只管铲。 */
void servo_lift_cycle_start(void);
/* 铲的一次"抬起 -> 保持 -> 放下"是否还在进行（main.c 的 F 序列用它等铲结束） */
uint8_t servo_lift_cycle_busy(void);
/* 铲当前是否在抬起位置（main.c 的 F 序列据此决定要不要先放下） */
uint8_t servo_lift_is_up(void);
/* 直接命令铲往下转满行程（到放下位置），并结束一切自动流程 */
void servo_lift_down(void);
/* K 键：连续升降开 / 关；开启期间收到其它舵机指令会自动关闭、以新指令为准 */
void servo_k_toggle(void);
/* 主循环里持续调用，负责 F/K 键的定时流程 */
void servo_poll(void);

#endif //MANUAL_CAR_STM32_SERVO_H
