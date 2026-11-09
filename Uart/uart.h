#ifndef __UART_H_
#define __UART_H_
#include <REGX51.H>
#include <stdio.h>

sbit LED=P1^2;

/* 左右轮为连续旋转舵机：1.5ms 停，±0.2ms 满速（1.7ms / 1.3ms）
 * 184 tick × 1.0851us = 0.200ms，正好是手册的满速点 */
#define MAX_SPEEDL 184
#define MAX_SPEEDR 184

enum
{
	Stop=1,
	Go,
	Back,
	Right,
	Left,
};

extern unsigned char Current_mode;

void Uart_Init(void);

#endif
