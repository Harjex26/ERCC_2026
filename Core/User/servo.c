//
// Created by LEGION on 2026/11/10.
//

#include "servo.h"

/* 舵机自动流程的相位 */
#define SERVO_PHASE_IDLE      0u  /* 无自动流程，舵机停在当前位置 */
#define SERVO_PHASE_PRE_DOWN  1u  /* F 键：先把舵机放下，等它走到位 */
#define SERVO_PHASE_HOLD_UP   2u  /* F 键：已抬起，等保持时间到自动放下 */
#define SERVO_PHASE_K_UP      3u  /* K 键：停在上位，等时间到放下 */
#define SERVO_PHASE_K_DOWN    4u  /* K 键：停在下位，等时间到抬起 */

static uint8_t  s_state = SERVO_LIFT_DOWN;    /* 当前语义位置：下位 / 上位 */
static uint8_t  s_phase = SERVO_PHASE_IDLE;
static uint32_t s_phase_tick = 0u;            /* 进入当前相位的时刻 */

/* 写 CCR1，并记录语义位置（K 键的上位也算"上位"） */
static void servo_write_pulse(uint16_t pulse, uint8_t state)
{
    htim1.Instance->CCR1 = pulse;
    s_state = state;
}

/* 写 E/F 用的标准下位 / 上位 */
static void servo_write(uint8_t state)
{
    servo_write_pulse((state == SERVO_LIFT_UP) ? SERVO_LIFT_UP_ANGLE_PULSE
                                               : SERVO_INIT_ANGLE_PULSE,
                      state);
}

void servo_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    s_phase = SERVO_PHASE_IDLE;
    servo_write(SERVO_LIFT_DOWN);
}

/* E 键：单次切换，并取消 F/K 键还没走完的流程 */
void servo_toggle(void)
{
    s_phase = SERVO_PHASE_IDLE;
    servo_write((s_state == SERVO_LIFT_UP) ? SERVO_LIFT_DOWN : SERVO_LIFT_UP);
}

/* F 键 / L-R 序列：抬起 -> 保持 -> 自动放下；已抬起则先放下再走一遍 */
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

/* 铲的一次升降是否还没走完 */
uint8_t servo_lift_cycle_busy(void)
{
    return (s_phase == SERVO_PHASE_PRE_DOWN || s_phase == SERVO_PHASE_HOLD_UP) ? 1u : 0u;
}

/* 铲当前是否停在抬起位置 */
uint8_t servo_lift_is_up(void)
{
    return (s_state == SERVO_LIFT_UP) ? 1u : 0u;
}

/* 直接命令铲放下，并结束一切自动流程 */
void servo_lift_down(void)
{
    servo_write(SERVO_LIFT_DOWN);
    s_phase = SERVO_PHASE_IDLE;
}

/* K 键：连续升降开 / 关；开启期间收到其它舵机指令（E/F/L/R）会由它们把相位改掉，
 * 即自动关闭 K，以新指令为准。关闭时回下位。 */
void servo_k_toggle(void)
{
    if (s_phase == SERVO_PHASE_K_UP || s_phase == SERVO_PHASE_K_DOWN)
    {
        /* 第二次按下：关闭连续升降，回到下位 */
        servo_write(SERVO_LIFT_DOWN);
        s_phase = SERVO_PHASE_IDLE;
    }
    else
    {
        /* 第一次按下：先抬到 K 的上位，之后由 servo_poll 推进 */
        servo_write_pulse(SERVO_K_UP_ANGLE_PULSE, SERVO_LIFT_UP);
        s_phase = SERVO_PHASE_K_UP;
        s_phase_tick = HAL_GetTick();
    }
}

/* 主循环调用：推进 F/K 键的定时流程 */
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
    else if (s_phase == SERVO_PHASE_K_UP)
    {
        if ((now - s_phase_tick) >= SERVO_K_UP_MS)
        {
            servo_write(SERVO_LIFT_DOWN);
            s_phase = SERVO_PHASE_K_DOWN;
            s_phase_tick = now;
        }
    }
    else if (s_phase == SERVO_PHASE_K_DOWN)
    {
        if ((now - s_phase_tick) >= SERVO_K_DOWN_MS)
        {
            servo_write_pulse(SERVO_K_UP_ANGLE_PULSE, SERVO_LIFT_UP);
            s_phase = SERVO_PHASE_K_UP;
            s_phase_tick = now;
        }
    }
}
