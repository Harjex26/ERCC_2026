//
// Created by LEGION on 2026/11/10.
//

#include "servo.h"

/* 舵机相位 */
#define SERVO_PHASE_IDLE        0u
#define SERVO_PHASE_F_LOWER_1   1u  /* F：铲本来抬起，先放下 */
#define SERVO_PHASE_F_RAISE     2u  /* F：抬起到顶 */
#define SERVO_PHASE_F_HOLD_UP   3u  /* F：到顶后保持 */
#define SERVO_PHASE_F_LOWER_2   4u  /* F：放下到底；也用于 K 关闭 / F 触发前先放下 */
#define SERVO_PHASE_E_MOVE      5u  /* E：抬起或放下一次 */
#define SERVO_PHASE_K_RAISE     6u  /* K：抬起 */
#define SERVO_PHASE_K_HOLD_UP   7u  /* K：到顶停留 */
#define SERVO_PHASE_K_LOWER     8u  /* K：放下 */
#define SERVO_PHASE_K_HOLD_DOWN 9u  /* K：到底停留 */

/* 动作进行中按下的命令：不打断当前这段转动，先排队，等它停住再执行（后按的覆盖先按的） */
#define SERVO_CMD_NONE  0u
#define SERVO_CMD_E     1u
#define SERVO_CMD_F     2u
#define SERVO_CMD_K     3u
#define SERVO_CMD_DOWN  4u

/* 位置归一化：0 = 放到底，SERVO_POS_FULL = 抬到顶；抬/放两个方向满行程时间可以不同 */
#define SERVO_POS_FULL  1000

/* 位置估算：0 = 放到底，SERVO_POS_FULL = 抬到顶（归一化，抬/放行程时间各自独立）。
 * 速度舵机没有位置反馈，这里用"已经转了多久、按对应方向的速度折算"推算；
 * 动作中途被打断也能算准剩余行程。 */
static int16_t  s_pos = 0;
/* 当前这段转动：方向 0 停 / 1 抬起 / 2 放下；
 * 起点位置 s_from、起点时刻 s_tick、本段计划时长 s_dur */
static uint8_t  s_dir = 0;
static int16_t  s_from = 0;
static uint32_t s_tick = 0;
static int16_t  s_dur = 0;
/* 本段转动方向对应的满行程时间，用来把转动时长折算成位置 */
static uint16_t s_full_ms = SERVO_UP_TRAVEL_MS;
/* 本段是否一直转到行程尽头：1 = 到 0（底部），2 = 到 SERVO_POS_FULL（顶部），0 = 不限 */
static uint8_t  s_end_snap = 0;
static uint8_t  s_phase = SERVO_PHASE_IDLE;
static uint8_t  s_pending = SERVO_CMD_NONE;

static void servo_drive(uint8_t dir)
{
    htim1.Instance->CCR1 =
        (dir == 1u) ? SERVO_UP_SPEED_PULSE : SERVO_DOWN_SPEED_PULSE;
    s_dir = dir;
}

static void servo_stop(void)
{
    htim1.Instance->CCR1 = SERVO_STOP_PULSE;
    s_dir = 0;
}

/* 估算当前位置：把正在进行的这段转动也算进去 */
static int16_t servo_pos_now(void)
{
    uint32_t elapsed;
    int32_t  p;

    if (s_dir == 0)
    {
        return s_pos;
    }
    elapsed = HAL_GetTick() - s_tick;
    if (elapsed > (uint32_t)s_dur)
    {
        elapsed = (uint32_t)s_dur;
    }
    if (s_dir == 1)
    {
        p = (int32_t)s_from + (int32_t)elapsed * SERVO_POS_FULL / s_full_ms;
    }
    else
    {
        p = (int32_t)s_from - (int32_t)elapsed * SERVO_POS_FULL / s_full_ms;
    }
    if (p < 0)
    {
        p = 0;
    }
    if (p > SERVO_POS_FULL)
    {
        p = SERVO_POS_FULL;
    }
    return (int16_t)p;
}

/* 从当前位置朝 dir（1 抬起 / 2 放下）方向转 ms 毫秒；
 * 超过剩余行程时按剩余行程截断，保证不会转过头 */
static void servo_drive_for(uint8_t dir, uint16_t ms)
{
    int16_t  p = servo_pos_now();
    uint16_t full;
    int32_t  max_ms;
    int32_t  want = (int32_t)ms;

    if (dir == 1u)
    {
        full   = SERVO_UP_TRAVEL_MS;
        max_ms = (int32_t)(SERVO_POS_FULL - p) * full / SERVO_POS_FULL;
    }
    else
    {
        full   = SERVO_DOWN_TRAVEL_MS;
        max_ms = (int32_t)p * full / SERVO_POS_FULL;
    }
    if (want > max_ms)
    {
        want = max_ms;
    }
    /* 这段要一路转到底 / 到顶时，结束时把估算位置吸附到端点，
     * 否则“还差不到 1ms 的剩余行程”会被取整成 0ms，位置残值永远清不掉 */
    if (want >= max_ms)
    {
        s_end_snap = (dir == 1u) ? 2u : 1u;
    }
    else
    {
        s_end_snap = 0u;
    }
    s_pos     = p;
    s_from    = p;
    s_tick    = HAL_GetTick();
    s_full_ms = full;
    s_dur     = (int16_t)want;
    if (want > 0)
    {
        servo_drive(dir);
    }
    else
    {
        servo_stop();
    }
}

/* 从当前位置开始走向 target（SERVO_LIFT_UP / SERVO_LIFT_DOWN），一直走到行程尽头 */
static void servo_start_move(uint8_t target)
{
    servo_drive_for((target == SERVO_LIFT_UP) ? 1u : 2u, 0xFFFFu);
}

/* 当前这段转动是否结束；结束就停住并结算位置估算 */
static uint8_t servo_move_done(uint32_t now)
{
    if ((int32_t)(now - s_tick) >= (int32_t)s_dur)
    {
        s_pos = servo_pos_now();   /* 把本段转动的实际位移结算进位置 */
        if (s_end_snap == 1u)
        {
            s_pos = 0;
        }
        else if (s_end_snap == 2u)
        {
            s_pos = (int16_t)SERVO_POS_FULL;
        }
        s_end_snap = 0u;
        servo_stop();
        return 1u;
    }
    return 0u;
}

/* 正在转动时先把命令排队：返回 1 表示已排队，本次不执行 */
static uint8_t servo_queue_if_moving(uint8_t cmd)
{
    if (s_dir != 0)
    {
        s_pending = cmd;
        return 1u;
    }
    return 0u;
}

void servo_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    s_pos = 0;      /* 上电假定铲已经在放下位置 */
    s_dir = 0;
    s_dur = 0;
    s_phase = SERVO_PHASE_IDLE;
    servo_stop();
}

/* E 键：抬起 / 放下切换一次；还抬着（哪怕半途）就放到最下面，已经到底就抬到最上面 */
void servo_toggle(void)
{
    if (servo_queue_if_moving(SERVO_CMD_E))
    {
        return;
    }
    s_phase = SERVO_PHASE_E_MOVE;
    servo_start_move((servo_pos_now() > 0) ? SERVO_LIFT_DOWN : SERVO_LIFT_UP);
}

/* F 键 / L-R 序列：抬起 -> 保持 -> 放下；发指令时已抬起则先放下再走一遍 */
void servo_lift_cycle_start(void)
{
    if (servo_queue_if_moving(SERVO_CMD_F))
    {
        return;
    }
    if (servo_pos_now() > 0)
    {
        s_phase = SERVO_PHASE_F_LOWER_1;
        servo_start_move(SERVO_LIFT_DOWN);
    }
    else
    {
        s_phase = SERVO_PHASE_F_RAISE;
        servo_start_move(SERVO_LIFT_UP);
    }
}

/* 铲的一次"升起 -> 保持 -> 落下"是否还在进行 */
uint8_t servo_lift_cycle_busy(void)
{
    return (s_phase == SERVO_PHASE_F_LOWER_1 || s_phase == SERVO_PHASE_F_RAISE ||
            s_phase == SERVO_PHASE_F_HOLD_UP  || s_phase == SERVO_PHASE_F_LOWER_2)
               ? 1u : 0u;
}

/* 铲当前是否在抬起位置（含还没走完的上升过程） */
uint8_t servo_lift_is_up(void)
{
    return (servo_pos_now() > 0) ? 1u : 0u;
}

/* 直接命令铲往下转回最下面，并结束一切自动流程 */
void servo_lift_down(void)
{
    if (servo_queue_if_moving(SERVO_CMD_DOWN))
    {
        return;
    }
    s_phase = SERVO_PHASE_F_LOWER_2;
    servo_start_move(SERVO_LIFT_DOWN);
}

/* K 键：连续升降开 / 关；开启期间收到其它舵机指令会由它们改掉相位，即自动关闭 K */
void servo_k_toggle(void)
{
    if (servo_queue_if_moving(SERVO_CMD_K))
    {
        return;
    }
    if (s_phase == SERVO_PHASE_K_RAISE || s_phase == SERVO_PHASE_K_HOLD_UP ||
        s_phase == SERVO_PHASE_K_LOWER || s_phase == SERVO_PHASE_K_HOLD_DOWN)
    {
        /* 第二次按下：关闭连续升降，先回到下位（只转剩余行程，不会多转） */
        if (servo_pos_now() > 0)
        {
            s_phase = SERVO_PHASE_F_LOWER_2;
            servo_start_move(SERVO_LIFT_DOWN);
        }
        else
        {
            s_phase = SERVO_PHASE_IDLE;
            servo_stop();
        }
    }
    else if (servo_pos_now() > 0)
    {
        /* 第一次按下，铲还抬着：先放到底，再开始循环 */
        s_phase = SERVO_PHASE_K_LOWER;
        servo_start_move(SERVO_LIFT_DOWN);
    }
    else
    {
        s_phase = SERVO_PHASE_K_RAISE;
        servo_drive_for(1u, SERVO_K_UP_TRAVEL_MS);
    }
}

/* 主循环调用：推进 F/E/K 键的定时流程 */
void servo_poll(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_phase)
    {
    case SERVO_PHASE_F_LOWER_1:
        if (servo_move_done(now))   /* 到位后再抬起 */
        {
            s_phase = SERVO_PHASE_F_RAISE;
            servo_start_move(SERVO_LIFT_UP);
        }
        break;

    case SERVO_PHASE_F_RAISE:
        if (servo_move_done(now))     /* 到顶：停住，开始保持计时 */
        {
            s_phase = SERVO_PHASE_F_HOLD_UP;
            s_tick = now;
        }
        break;

    case SERVO_PHASE_F_HOLD_UP:
        if ((now - s_tick) >= SERVO_LIFT_HOLD_MS)
        {
            s_phase = SERVO_PHASE_F_LOWER_2;
            servo_start_move(SERVO_LIFT_DOWN);
        }
        break;

    case SERVO_PHASE_F_LOWER_2:
        if (servo_move_done(now))   /* 到底：停住 */
        {
            s_phase = SERVO_PHASE_IDLE;
        }
        break;

    case SERVO_PHASE_E_MOVE:
        if (servo_move_done(now))               /* E 单次动作走完即停 */
        {
            s_phase = SERVO_PHASE_IDLE;
        }
        break;

    case SERVO_PHASE_K_RAISE:
        if (servo_move_done(now))
        {
            s_phase = SERVO_PHASE_K_HOLD_UP;
            s_tick = now;
        }
        break;

    case SERVO_PHASE_K_HOLD_UP:
        if ((now - s_tick) >= SERVO_K_UP_MS)
        {
            s_phase = SERVO_PHASE_K_LOWER;
            /* 放下：最多转 K_DOWN_TRAVEL_MS，且超过回到底部的行程会自动截断 */
            servo_drive_for(2u, SERVO_K_DOWN_TRAVEL_MS);
        }
        break;

    case SERVO_PHASE_K_LOWER:
        if (servo_move_done(now))
        {
            s_phase = SERVO_PHASE_K_HOLD_DOWN;
            s_tick = now;
        }
        break;

    case SERVO_PHASE_K_HOLD_DOWN:
        if ((now - s_tick) >= SERVO_K_DOWN_MS)
        {
            s_phase = SERVO_PHASE_K_RAISE;
            servo_drive_for(1u, SERVO_K_UP_TRAVEL_MS);
        }
        break;

    default:
        break;
    }

    /* 这段转动已经停住：执行转动期间排队的命令（后按的覆盖先按的） */
    if (s_dir == 0 && s_pending != SERVO_CMD_NONE)
    {
        const uint8_t cmd = s_pending;

        s_pending = SERVO_CMD_NONE;
        switch (cmd)
        {
        case SERVO_CMD_E:    servo_toggle();           break;
        case SERVO_CMD_F:    servo_lift_cycle_start(); break;
        case SERVO_CMD_K:    servo_k_toggle();         break;
        case SERVO_CMD_DOWN: servo_lift_down();        break;
        default:             break;
        }
    }
}
