#ifndef __DRV_SERVO_H__
#define __DRV_SERVO_H__

#include "main.h"

/*
 * 连续旋转舵机 DM-S3003 驱动（两路）
 *
 * 控制信号：20ms 周期，高电平脉宽决定转速和方向，以舵机说明书为准：
 *   1.5ms            停止位
 *   1.1ms            全速顺时针；1.1ms~1.5ms 之间顺时针速度逐渐降低
 *   1.9ms            全速逆时针；1.5ms~1.9ms 之间逆时针速度逐渐降低
 *   速度为 0         持续输出 1.5ms 停止位；断信号时轮子会自己乱转/抖动
 *
 * 实现方式：TIM2 每 10us 触发一次更新中断（PSC=72-1，ARR=10-1），
 *           中断里用两路普通 GPIO 软件模拟 PWM：
 *           Wheel_L(PE11) -> 左轮，Wheel_R(PE13) -> 右轮。
 *           一个 20ms 周期 = 2000 个 tick。
 *
 * 速度接口：-100 ~ +100
 *   +100 全速前进，0 停止（持续输出 1.5ms 停止位），-100 全速后退；
 *   左右都为正时直行，左右一正一负时原地转向；
 *   左右轮对装方向相反，已在驱动内部做镜像。
 */

/* 一个 PWM 周期的 tick 数：10us * 2000 = 20ms */
#define SERVO_PERIOD_TICKS     2000u

/* 停止位脉宽：1.5ms = 150 tick */
#define SERVO_NEUTRAL_TICKS    150u

/* 全速时相对停止位的偏移 tick 数：0.4ms = 40 tick（全速脉宽 1.9ms / 1.1ms） */
#define SERVO_FULL_OFFSET_TICKS 40u

/*
 * 速度量程上限：100 = 全速（偏移 0.4ms，脉宽 1.9ms / 1.1ms）。
 * 超过 100 只是把脉宽继续往外顶（>120 会出 1.0~2.0ms 的有效范围），所以统一夹在 ±100。
 */
#define SERVO_SPEED_MAX        100

/* 速度为 0 时的脉宽：1.5ms 停止位（必须持续给信号，断信号轮子会乱转） */
#define SERVO_STOP_PULSE       SERVO_NEUTRAL_TICKS

/* 轮子总开关 WHEEL_DISABLE 在 app_config.h 里统一配置 */
#include "app_config.h"

/* 初始化：两路引脚拉低、目标脉宽为停止位 1.5ms，启动 TIM2 更新中断 */
void servo_init(void);

/* 设置左右轮速度，范围 -100 ~ +100；传 0 表示停止（持续输出 1.5ms 停止位） */
void servo_speed_set(int8_t speed_left, int8_t speed_right);

/* 读取上一次真正生效的左右轮速度（-100 ~ +100），供串口调试打印 */
void servo_get_speed(int8_t *speed_left, int8_t *speed_right);

/* TIM2 更新中断里调用：输出两路 20ms 周期、10us 分辨率的软件 PWM */
void servo_tick(void);

/* ==================== 铲子舵机（TIM8_CH1 / PC6，位置舵机） ====================
 *
 * 直接用 CCR1 给脉宽（单位 us），不做角度换算：1950 = 放下，1500 = 抬起。
 * TIM8 由 CubeMX 配置成 PSC=72-1、ARR=20000-1（1us 计数、20ms 周期），
 * 所以 CCR1 的数值就是高电平脉宽的微秒数。
 */
#define SHOVEL_CCR_DOWN         1910u    /* 铲子放下位置 */
#define SHOVEL_CCR_UP           1580u    /* 铲子抬起位置 */

/* 铲子触发：只看正前方那一路（TOF3，索引 2，0°），本次测距有效、距离落在
 * (TOF200C_ENEMY_MIN_DISTANCE_MM, SHOVEL_DETECT_MAX_MM) 区间内才允许抬铲。
 * 上界是舵机自己的概念；下界复用了 TOF 的敌人近距门限 */
#define SHOVEL_DETECT_MAX_MM    200U

/* 启动 TIM8_CH1 的 PWM 输出，并把铲子停在放下位置（main.c 上电调用一次） */
void servo_shovel_init(void);

/*
 * 铲子动作状态机：attackTask 每 20ms 调用一次。
 * 内部只读 TOF3（索引 2）：测距有效且距离 < SHOVEL_DETECT_MAX_MM 并连续维持一段时间后抬铲，
 * 保持一会儿自动放下，放下回位后再重新累计；只要一直检测到就一直抬放。
 * 全程不做角度换算，只改 TIM8->CCR1。
 */
void servo_angle_update(void);

#endif
