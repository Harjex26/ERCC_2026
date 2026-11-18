#ifndef __DRV_SERVO_H__
#define __DRV_SERVO_H__

#include "main.h"

/*
 * 连续旋转舵机 DM-S3003 驱动（两路）
 *
 * 控制信号：20ms 周期，高电平脉宽决定转速和方向，以舵机说明书为准：
 *   1.5ms            停止位
 *   1.3ms            全速顺时针；1.3ms~1.5ms 之间顺时针速度逐渐降低
 *   1.7ms            全速逆时针；1.5ms~1.7ms 之间逆时针速度逐渐降低
 *   不给脉冲         速度为 0 时完全不输出脉冲，引脚保持低电平
 *
 * 实现方式：TIM2 每 10us 触发一次更新中断（PSC=72-1，ARR=10-1），
 *           中断里用两路普通 GPIO 软件模拟 PWM：
 *           Wheel_L(PE11) -> 左轮，Wheel_R(PE13) -> 右轮。
 *           一个 20ms 周期 = 2000 个 tick。
 *
 * 速度接口：-100 ~ +100
 *   +100 全速前进，0 停止（引脚常低、不给信号），-100 全速后退；
 *   左右都为正时直行，左右一正一负时原地转向；
 *   左右轮对装方向相反，已在驱动内部做镜像。
 */

/* 一个 PWM 周期的 tick 数：10us * 2000 = 20ms */
#define SERVO_PERIOD_TICKS     2000u

/* 停止位脉宽：1.5ms = 150 tick */
#define SERVO_NEUTRAL_TICKS    150u

/* 全速时相对停止位的偏移 tick 数：0.2ms = 20 tick */
#define SERVO_FULL_OFFSET_TICKS 20u

/* 速度为 0 时的脉宽：不输出脉冲，引脚保持低电平 */
#define SERVO_STOP_PULSE       0u

/* 初始化：两路引脚拉低、目标脉宽为停止（不给信号），启动 TIM2 更新中断 */
void servo_init(void);

/* 设置左右轮速度，范围 -100 ~ +100；传 0 表示不给信号、引脚常低 */
void servo_speed_set(int8_t speed_left, int8_t speed_right);

/* TIM2 更新中断里调用：输出两路 20ms 周期、10us 分辨率的软件 PWM */
void servo_tick(void);

#endif
