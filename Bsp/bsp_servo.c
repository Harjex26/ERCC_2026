#include "main.h"
#include "tim.h"
#include "bsp_servo.h"

servo_handle servo_control_left;
servo_handle servo_control_right;

// 速度限幅
void limit_speed(void){
    servo_control_left.speed = servo_control_left.speed >= MAX_SPEED_LEFT? MAX_SPEED_LEFT: servo_control_left.speed;
    servo_control_left.speed = servo_control_left.speed <= MIN_SPEED_LEFT? MIN_SPEED_LEFT: servo_control_left.speed;
    servo_control_right.speed = servo_control_right.speed >= MAX_SPEED_RIGHT? MAX_SPEED_RIGHT: servo_control_right.speed;
    servo_control_right.speed = servo_control_right.speed <= MIN_SPEED_RIGHT? MIN_SPEED_RIGHT: servo_control_right.speed;
}

// 发送PWM信号控舵机
void servo_send(void){                                                                                                  
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,servo_control_left.speed);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,servo_control_right.speed);
}
