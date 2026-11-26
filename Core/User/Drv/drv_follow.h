#ifndef __DRV_FOLLOW_H__
#define __DRV_FOLLOW_H__

#include "main.h"

/* 灰度去抖次数：连续 N 次读到白才认 1，否则为 0（attackTask 20ms 一次，5 次约 100ms） */
#ifndef GRAY_FILTER_COUNT
#define GRAY_FILTER_COUNT 5u
#endif

extern uint8_t B1,B2,B3,B4,B5,B6,B7,B8,F1,F2;

void follow(void);

#endif
