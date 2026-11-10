//
// Created by LEGION on 2026/11/10.
//

#ifndef MANUAL_CAR_STM32_SERVO_H
#define MANUAL_CAR_STM32_SERVO_H

#include "main.h"
#include "tim.h"

enum
{
    SERVO_LIFT_DOWN = 0,
    SERVO_LIFT_UP = 1,
};

#define SERVO_INIT_ANGLE_PULSE 1850
#define SERVO_LIFT_UP_ANGLE_PULSE 2500

void servo_init(void);
void servo_lift_update(uint8_t state);

#endif //MANUAL_CAR_STM32_SERVO_H