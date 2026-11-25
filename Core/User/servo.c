//
// Created by LEGION on 2026/11/10.
//

#include "servo.h"

/* 舵机相位：所有"朝某个方向转 SERVO_TRAVEL_MS 再停"的动作都在这里统一推进 */
#define SERVO_PHASE_IDLE        0u
#define SERVO_PHASE_F_LOWER_1   1u  /* F：铲本来抬起，先放下 */
#define SERVO_PHASE_F_RAISE     2u  /* F：抬起到顶 */
#define SERVO_PHASE_F_HOLD_UP   3u  /* F：到顶后保持 */
#define SERVO_PHASE_F_LOWER_2   4u  /* F：放下到底；也用于 K 关闭时归位 */
#define SERVO_PHASE_E_UP        5u  /* E：抬起 */
#define SERVO_PHASE_E_DOWN      6u  /* E：放下 */
#define SERVO_PHASE_K_RAISE     7u  /* K：抬起 */
#define SERVO_PHASE_K_HOLD_UP   8u  /* K：到顶停留 */
#define SERVO_PHASE_K_LOWER     9u  /* K：放下 */
#define SERVO_PHASE_K_HOLD_DOWN 10u /* K：到底停留 */

/* 逻辑位置：上一条指令要让铲去的位置（没有位置反馈，只能这样记） */
static uint8_t  s_state = SERVO_LIFT_DOWN;
static uint8_t  s_phase = SERVO_PHASE_IDLE;
static uint32_t s_phase_tick = 0u;            /* 进入当前相位的时刻 */

/* 发速度脉宽：>1500 抬起，<1500 放下 */
static void servo_drive(uint8_t dir)
{
    htim1.Instance->CCR1 = (dir == SERVO_LIFT_UP) ? SERVO_UP_SPEED_PULSE
                                                  : SERVO_DOWN_SPEED_PULSE;
}

/* 发 1500，舵机停住 */
static void servo_stop(void)
{
    htim1.Instance->CCR1 = SERVO_STOP_PULSE;
}

/* 当前相位是否已经转满行程 */
static uint8_t servo_travel_done(uint32_t now)
{
    return ((now - s_phase_tick) >= SERVO_TRAVEL_MS) ? 1u : 0u;
}

void servo_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    s_phase = SERVO_PHASE_IDLE;
    s_state = SERVO_LIFT_DOWN;   /* 上电假定铲已经在放下位置 */
    servo_stop();
}

/* E 键：抬起 / 放下切换一次，从当前位置向相反方向转满行程 */
void servo_toggle(void)
{
    s_phase_tick = HAL_GetTick();
    if (s_state == SERVO_LIFT_UP)
    {
        s_state = SERVO_LIFT_DOWN;
        servo_drive(SERVO_LIFT_DOWN);
        s_phase = SERVO_PHASE_E_DOWN;
    }
    else
    {
        s_state = SERVO_LIFT_UP;
        servo_drive(SERVO_LIFT_UP);
        s_phase = SERVO_PHASE_E_UP;
    }
}

/* F 键 / L-R 序列：抬起 -> 保持 -> 放下；发指令时已抬起则先放下再走一遍 */
void servo_lift_cycle_start(void)
{
    s_phase_tick = HAL_GetTick();
    if (s_state == SERVO_LIFT_UP)
    {
        s_state = SERVO_LIFT_DOWN;
        servo_drive(SERVO_LIFT_DOWN);
        s_phase = SERVO_PHASE_F_LOWER_1;
    }
    else
    {
        s_state = SERVO_LIFT_UP;
        servo_drive(SERVO_LIFT_UP);
        s_phase = SERVO_PHASE_F_RAISE;
    }
}

/* 铲的一次"升起 -> 保持 -> 落下"是否还在进行 */
uint8_t servo_lift_cycle_busy(void)
{
    return (s_phase == SERVO_PHASE_F_LOWER_1 || s_phase == SERVO_PHASE_F_RAISE ||
            s_phase == SERVO_PHASE_F_HOLD_UP  || s_phase == SERVO_PHASE_F_LOWER_2)
               ? 1u : 0u;
}

/* 铲当前是否在抬起位置 */
uint8_t servo_lift_is_up(void)
{
    return (s_state == SERVO_LIFT_UP) ? 1u : 0u;
}

/* 直接命令铲往下转满行程到放下位置，并结束一切自动流程 */
void servo_lift_down(void)
{
    s_state = SERVO_LIFT_DOWN;
    s_phase = SERVO_PHASE_F_LOWER_2;
    s_phase_tick = HAL_GetTick();
    servo_drive(SERVO_LIFT_DOWN);
}

/* K 键：连续升降开 / 关；开启期间收到其它舵机指令会由它们改掉相位，即自动关闭 K */
void servo_k_toggle(void)
{
    s_phase_tick = HAL_GetTick();

    if (s_phase == SERVO_PHASE_K_RAISE || s_phase == SERVO_PHASE_K_HOLD_UP ||
        s_phase == SERVO_PHASE_K_LOWER || s_phase == SERVO_PHASE_K_HOLD_DOWN)
    {
        /* 第二次按下：关闭连续升降，回下位 */
        if (s_state == SERVO_LIFT_UP)
        {
            s_state = SERVO_LIFT_DOWN;
            s_phase = SERVO_PHASE_F_LOWER_2;
            servo_drive(SERVO_LIFT_DOWN);
        }
        else
        {
            s_phase = SERVO_PHASE_IDLE;
            servo_stop();
        }
    }
    else
    {
        /* 第一次按下：开始连续升降 */
        if (s_state == SERVO_LIFT_UP)
        {
            s_state = SERVO_LIFT_DOWN;
            s_phase = SERVO_PHASE_K_LOWER;
            servo_drive(SERVO_LIFT_DOWN);
        }
        else
        {
            s_state = SERVO_LIFT_UP;
            s_phase = SERVO_PHASE_K_RAISE;
            servo_drive(SERVO_LIFT_UP);
        }
    }
}

/* 主循环调用：推进 F/E/K 键的定时流程 */
void servo_poll(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_phase)
    {
    case SERVO_PHASE_F_LOWER_1:
        if (servo_travel_done(now))          /* 先放到底，再抬起 */
        {
            servo_stop();
            s_state = SERVO_LIFT_UP;
            s_phase = SERVO_PHASE_F_RAISE;
            s_phase_tick = now;
            servo_drive(SERVO_LIFT_UP);
        }
        break;

    case SERVO_PHASE_F_RAISE:
        if (servo_travel_done(now))          /* 到顶：停住，开始保持计时 */
        {
            servo_stop();
            s_phase = SERVO_PHASE_F_HOLD_UP;
            s_phase_tick = now;
        }
        break;

    case SERVO_PHASE_F_HOLD_UP:
        if ((now - s_phase_tick) >= SERVO_LIFT_HOLD_MS)
        {
            s_state = SERVO_LIFT_DOWN;
            s_phase = SERVO_PHASE_F_LOWER_2;
            s_phase_tick = now;
            servo_drive(SERVO_LIFT_DOWN);
        }
        break;

    case SERVO_PHASE_F_LOWER_2:
        if (servo_travel_done(now))          /* 放到底：停住 */
        {
            servo_stop();
            s_phase = SERVO_PHASE_IDLE;
        }
        break;

    case SERVO_PHASE_E_UP:
    case SERVO_PHASE_E_DOWN:
        if (servo_travel_done(now))          /* E 单次动作转满行程即停 */
        {
            servo_stop();
            s_phase = SERVO_PHASE_IDLE;
        }
        break;

    case SERVO_PHASE_K_RAISE:
        if (servo_travel_done(now))
        {
            servo_stop();
            s_phase = SERVO_PHASE_K_HOLD_UP;
            s_phase_tick = now;
        }
        break;

    case SERVO_PHASE_K_HOLD_UP:
        if ((now - s_phase_tick) >= SERVO_K_UP_MS)
        {
            s_state = SERVO_LIFT_DOWN;
            s_phase = SERVO_PHASE_K_LOWER;
            s_phase_tick = now;
            servo_drive(SERVO_LIFT_DOWN);
        }
        break;

    case SERVO_PHASE_K_LOWER:
        if (servo_travel_done(now))
        {
            servo_stop();
            s_phase = SERVO_PHASE_K_HOLD_DOWN;
            s_phase_tick = now;
        }
        break;

    case SERVO_PHASE_K_HOLD_DOWN:
        if ((now - s_phase_tick) >= SERVO_K_DOWN_MS)
        {
            s_state = SERVO_LIFT_UP;
            s_phase = SERVO_PHASE_K_RAISE;
            s_phase_tick = now;
            servo_drive(SERVO_LIFT_UP);
        }
        break;

    default:
        break;
    }
}
