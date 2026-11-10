//
// Created by LEGION on 2026/11/10.
//

#include "servo.h"

void servo_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    htim1.Instance->CCR1 = SERVO_INIT_ANGLE_PULSE;
}

void servo_lift_update(uint8_t state)
{
    if (state == SERVO_LIFT_DOWN)
    {
        htim1.Instance->CCR1 = SERVO_INIT_ANGLE_PULSE;
    }
    else if (state == SERVO_LIFT_UP)
    {
        htim1.Instance->CCR1 = SERVO_LIFT_UP_ANGLE_PULSE;
    }
}
