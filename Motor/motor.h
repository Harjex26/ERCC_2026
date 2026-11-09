#ifndef __MOTOR_H_
#define __MOTOR_H_
#include <REGX51.H>
#include "uart.h"

#define Rv_zero 0
#define Lv_zero 0

extern int Rv,Lv;
extern unsigned int speedleft,speedright;
void InitTimer0(void);
#endif
