#ifndef __BSP_SERVO_H__
#define __BSP_SERVO_H__

#include "main.h"

#define MAX_SPEED_LEFT 2500
#define MIN_SPEED_LEFT 500
#define STOP_SPEED_LEFT 1490

#define MAX_SPEED_RIGHT 2500
#define MIN_SPEED_RIGHT 500
#define STOP_SPEED_RIGHT 1490


typedef struct {
    uint16_t speed;
    uint8_t direction;
}servo_handle;

extern servo_handle servo_control_left;
extern servo_handle servo_control_right;

void servo_send(void);
void limit_speed(void);

#endif
