#include "main.h"
#include "../Bsp/bsp_servo.h"
#include "tim.h"
#include "drv_servo.h"

// ÉèÖÃËÙ¶È,-100~100
void servo_speed_set(int8_t refspeedL,int8_t refspeedR)
{
    refspeedL = -refspeedL;
    servo_control_left.speed = 10 * (refspeedR + 100) + 500;
    servo_control_right.speed =  10 * (refspeedL + 100) + 500;
	  limit_speed();
	  servo_send();
}

