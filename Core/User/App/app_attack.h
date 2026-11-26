#ifndef __APP_ATTACK_H__
#define __APP_ATTACK_H__

#include "main.h"

/* 敌人相对车头的方位角（单位：度）：-90 最左，0 正前，+90 最右 */
extern volatile int16_t enemy_bearing_deg;

/* 1：本轮 5 路测距找到了敌人；0：没找到，enemy_bearing_deg 无意义 */
extern volatile uint8_t enemy_bearing_valid;

/* 调试用：attackTask 循环次数（判断 attack 任务是否在运行） */
extern volatile uint32_t attack_loop_count;

/* 调试用：最近一次 boundary_escape() 的返回值（0=正常，1=压白出场应急中） */
extern volatile uint8_t attack_escape_active;

/* 调试用：出界应急剩余旋转时间 / 剩余直走时间（ms） */
extern volatile uint16_t attack_spin_ms_left;
extern volatile uint16_t attack_forward_ms_left;

/* 根据 5 路测距拟合敌人方位，结果发布到 enemy_bearing_deg / enemy_bearing_valid */
void enemy_track(void);

#endif
