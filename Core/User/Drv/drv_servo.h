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

/* 全速时相对停止位的偏移 tick 数：0.2ms = 20 tick */
#define SERVO_FULL_OFFSET_TICKS 20u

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

/* ==================== 270° 位置舵机（TIM8_CH1 / PC6） ====================
 *
 * 控制信号：硬件 PWM，TIM8 由 CubeMX 配置为 PSC=72-1、ARR=20000-1，
 *           即计数 1us、周期 20ms(50Hz)；PC6 复用推挽已在 MX_TIM8_Init() 里配好，
 *           main.c 已调用 MX_TIM8_Init()，这里只需要启动通道并改比较值。
 *
 * 角度映射：0° -> 0.5ms，270° -> 2.5ms（常见 270° 舵机规格）；
 *           若实际舵机是 0.5~2.5ms 的其它角度（如 180°），改下面的宏即可。
 *
 * 用法：main.c 的 USER CODE 2 里调用 servo_angle_init()，
 *       之后任意位置用 servo_set_angle(角度) 控制。
 */
#define SERVO_ANGLE_MIN_DEG     0.0f     /* 最小角度 */
#define SERVO_ANGLE_MAX_DEG     270.0f   /* 最大角度 */
#define SERVO_PULSE_MIN_US      500u     /* 0° 对应的高电平脉宽(us) */
#define SERVO_PULSE_MAX_US      2500u    /* 270° 对应的高电平脉宽(us) */
#define SERVO_ANGLE_INIT_DEG    0.0f     /* 初始化角度，想上电回中位可改 135.0f */

/* 初始化 TIM8_CH1 舵机：先设定初始角度，再启动 PWM 输出 */
void servo_angle_init(void);

/* 设置舵机角度：0 ~ 270°，超出范围自动限幅 */
void servo_set_angle(float angle_deg);

#endif
