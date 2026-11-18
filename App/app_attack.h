#ifndef __APP_ATTACK_H__
#define __APP_ATTACK_H__

#include "main.h"

/* 敌人相对车头的方位角（单位：度）：-90 最左，0 正前，+90 最右 */
extern volatile int16_t enemy_bearing_deg;

/* 1：本轮 5 路测距找到了敌人；0：没找到，enemy_bearing_deg 无意义 */
extern volatile uint8_t enemy_bearing_valid;

/* 根据 5 路测距拟合敌人方位，结果发布到 enemy_bearing_deg / enemy_bearing_valid */
void enemy_track(void);

#endif
