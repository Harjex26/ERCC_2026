//
// Created by LEGION on 2026/11/10.
//
// 连续旋转舵机 (DM-S3003) 驱动
// 控制信号：20ms 周期，脉宽偏离 1.5ms 越多转速越高（1.1ms 顺时针快，1.9ms 逆时针快）。
// 停止时不输出脉冲，PA3/PB10 两路引脚保持常低，舵机断电不动作。
// 两路 PWM 由 PA3(Wheel_L)、PB10(Wheel_R) 两个普通 GPIO 软件模拟，
// 时基来自 TIM2 的更新中断（10us 一次，一个周期 2000 tick）。

#include "wheel.h"
#include "tim.h"

/* ==================== 可调参数 ==================== */
/* 一个 PWM 周期的 tick 数：10us * 2000 = 20ms */
#define WHEEL_PERIOD_TICKS   2000u

/* 脉宽，单位 tick（1 tick = 10us） */
#define PULSE_STOP           0u     /* 停止：脉宽为 0，不输出脉冲、引脚保持常低 */

/* 每个轮子每个方向的脉宽：偏离 1.5ms(150 tick) 越远，转速越高。
 * 默认 1.1ms / 1.9ms；实测还嫌慢就继续往 90 / 210 调（建议不要超出 0.9~2.1ms）。
 * 左右轮转速不一致时，用这 4 个宏单独补偿。 */
#define PULSE_L_CW           110u   /* 左轮顺时针：1.1ms */
#define PULSE_L_CCW          250u   /* 左轮逆时针：2.5ms / 1.7ms*/
#define PULSE_R_CW           110u   /* 右轮顺时针：1.1ms */
#define PULSE_R_CCW          250u   /* 右轮逆时针：2.5ms / 1.7ms */

/* 方向：0 = 停，1 = 顺时针，2 = 逆时针 */
#define DIR_STOP             0u
#define DIR_CW               1u
#define DIR_CCW              2u

/* 如果实测某个轮子转向反了，把对应宏改成 1 */
#define WHEEL_L_INVERT       0
#define WHEEL_R_INVERT       0
/* ================================================== */

/* 目标脉宽，中断里使用 */
static volatile uint16_t s_pulse_l = PULSE_STOP;
static volatile uint16_t s_pulse_r = PULSE_STOP;
/* 当前周期内的 tick 计数 */
static volatile uint16_t s_tick = 0;

static uint16_t left_dir_to_pulse(uint8_t dir)
{
    if (dir == DIR_CW)
    {
        return PULSE_L_CW;
    }
    if (dir == DIR_CCW)
    {
        return PULSE_L_CCW;
    }
    return PULSE_STOP;
}

static uint16_t right_dir_to_pulse(uint8_t dir)
{
    if (dir == DIR_CW)
    {
        return PULSE_R_CW;
    }
    if (dir == DIR_CCW)
    {
        return PULSE_R_CCW;
    }
    return PULSE_STOP;
}

/* 初始化：两路输出低电平，状态置为停止 */
void wheel_init(void)
{
    s_tick = 0;
    s_pulse_l = PULSE_STOP;
    s_pulse_r = PULSE_STOP;
    HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_RESET);
}

/*
 * @brief 用于切换轮子运动状态
 * @param state WHEEL_STOP / WHEEL_FORWARD / WHEEL_BACKWARD / WHEEL_LEFT / WHEEL_RIGHT
 */
void wheel(uint8_t state)
{
    uint8_t l_dir = DIR_STOP;
    uint8_t r_dir = DIR_STOP;

    switch (state)
    {
    case WHEEL_FORWARD:
        l_dir = DIR_CCW;
        r_dir = DIR_CW;
        break;
    case WHEEL_BACKWARD:
        l_dir = DIR_CW;
        r_dir = DIR_CCW;
        break;
    case WHEEL_LEFT:
        l_dir = DIR_CW;
        r_dir = DIR_CW;
        break;
    case WHEEL_RIGHT:
        l_dir = DIR_CCW;
        r_dir = DIR_CCW;
        break;
    case WHEEL_STOP:
    default:
        l_dir = DIR_STOP;
        r_dir = DIR_STOP;
        break;
    }

    if (WHEEL_L_INVERT && l_dir != DIR_STOP)
    {
        l_dir = (l_dir == DIR_CW) ? DIR_CCW : DIR_CW;
    }
    if (WHEEL_R_INVERT && r_dir != DIR_STOP)
    {
        r_dir = (r_dir == DIR_CW) ? DIR_CCW : DIR_CW;
    }

    s_pulse_l = left_dir_to_pulse(l_dir);
    s_pulse_r = right_dir_to_pulse(r_dir);
}

/* TIM2 更新中断里调用：产生两路 20ms 周期、10us 分辨率的软件 PWM */
void wheel_tick(void)
{
    uint16_t t = s_tick;

    if (t < s_pulse_l)
    {
        HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_RESET);
    }

    if (t < s_pulse_r)
    {
        HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_RESET);
    }

    t++;
    if (t >= WHEEL_PERIOD_TICKS)
    {
        t = 0;
    }
    s_tick = t;
}

/* HAL 定时器更新回调：转给轮子软件 PWM 处理 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        wheel_tick();
    }
}
