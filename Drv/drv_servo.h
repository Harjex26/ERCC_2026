#ifndef __DRV_SERVO_H__
#define __DRV_SERVO_H__

#include "main.h"

/*
 * 连续旋转舵机（DM-S3003）驱动
 *
 * 控制信号：20ms 周期，高电平脉宽决定转向和转速（以厂家说明文档为准）
 *   1.5ms            停止
 *   1.3ms            全速顺时针；1.3ms~1.5ms 之间顺时针速度逐渐降低
 *   1.7ms            全速逆时针；1.5ms~1.7ms 之间逆时针速度逐渐降低
 *
 * 实现方式：TIM2 每 10us 产生一次更新中断（PSC=72-1，ARR=10-1），
 *           在中断里用两个普通 GPIO 软件模拟 PWM：
 *           Wheel_L(PE11) -> 左轮，Wheel_R(PE13) -> 右轮。
 *           一个 20ms 周期 = 2000 个 tick。
 *
 * 速度接口：-100 ~ +100
 *   +100 该轮全速前进，0 停止，-100 该轮全速后退；
 *   两侧都为正时小车直行。左右轮对装方向相反，已在内部按镜像处理。
 */

/* 一个 PWM 周期的 tick 数：10us * 2000 = 20ms */
#define SERVO_PERIOD_TICKS     2000u

/* 中位（停止）脉宽：1.5ms = 150 tick */
#define SERVO_NEUTRAL_TICKS    150u

/* 全速时相对中位偏移的 tick 数：0.2ms = 20 tick */
#define SERVO_FULL_OFFSET_TICKS 20u

/* 初始化：两路输出低电平，目标脉宽置中位，启动 TIM2 更新中断 */
void servo_init(void);

/* 设置左右轮速度，范围 -100 ~ +100，超出部分自动限幅 */
void servo_speed_set(int8_t speed_left, int8_t speed_right);

/* TIM2 更新中断里调用：产生两路 20ms 周期、10us 分辨率的软件 PWM */
void servo_tick(void);

#endif
