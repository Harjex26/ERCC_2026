#ifndef __SERVO_H_
#define __SERVO_H_

#include <REGX51.H>

#define SERVO_INITIAL_ANGLE 145U   /* must stay inside SERVO_MIN_ANGLE..SERVO_MAX_ANGLE */

#define SERVO_MIN_ANGLE  10U    /* 1.003ms */
#define SERVO_MAX_ANGLE 260U    /* 1.999ms */

void Servo_Timer0_Init(void);
void Servo_SetAngle(unsigned int angle);

#endif
