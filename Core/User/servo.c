//
// Created by LEGION on 2026/11/10.
//

#include "servo.h"

/* F 键自动流程的相位 */
#define SERVO_PHASE_IDLE      0u  /* 无自动流程，舵机停在当前位置 */
#define SERVO_PHASE_PRE_DOWN  1u  /* 先把舵机放下，等它走到位 */
#define SERVO_PHASE_HOLD_UP   2u  /* 已抬起，等保持时间到 */

static uint8_t  s_state = SERVO_LIFT_DOWN;    /* 舵机当前目标位置 */
static uint8_t  s_phase = SERVO_PHASE_IDLE;
static uint32_t s_phase_tick = 0u;            /* 进入当前相位的时刻 */

/* 写 CCR1，并记录目标位置 */
static void servo_write(uint8_t state)
{
    htim1.Instance->CCR1 =
        (state == SERVO_LIFT_UP) ? SERVO_LIFT_UP_ANGLE_PULSE : SERVO_INIT_ANGLE_PULSE;
    s_state = state;
}

void servo_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    s_phase = SERVO_PHASE_IDLE;
    servo_write(SERVO_LIFT_DOWN);
}

/* E 键：单次切换，并取消 F 键的自动放下 */
void servo_toggle(void)
{
    s_phase = SERVO_PHASE_IDLE;
    servo_write((s_state == SERVO_LIFT_UP) ? SERVO_LIFT_DOWN : SERVO_LIFT_UP);
}

/* F 键：抬起 -> 保持 -> 自动放下；按下时已抬起则先放下再走一遍 */
void servo_lift_cycle_start(void)
{
    if (s_state == SERVO_LIFT_UP)
    {
        servo_write(SERVO_LIFT_DOWN);
        s_phase = SERVO_PHASE_PRE_DOWN;
    }
    else
    {
        servo_write(SERVO_LIFT_UP);
        s_phase = SERVO_PHASE_HOLD_UP;
    }
    s_phase_tick = HAL_GetTick();
}

/* 主循环调用：推进 F 键的定时流程 */
void servo_poll(void)
{
    uint32_t now = HAL_GetTick();

    if (s_phase == SERVO_PHASE_PRE_DOWN)
    {
        if ((now - s_phase_tick) >= SERVO_PRE_DOWN_MS)
        {
            servo_write(SERVO_LIFT_UP);
            s_phase = SERVO_PHASE_HOLD_UP;
            s_phase_tick = now;
        }
    }
    else if (s_phase == SERVO_PHASE_HOLD_UP)
    {
        if ((now - s_phase_tick) >= SERVO_LIFT_HOLD_MS)
        {
            servo_write(SERVO_LIFT_DOWN);
            s_phase = SERVO_PHASE_IDLE;
        }
    }
}
