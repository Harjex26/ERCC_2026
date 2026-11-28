#include "main.h"
#include "tim.h"
#include "drv_servo.h"
#include "app_guide.h"

/* 编译期检查：抬铲的检测范围必须比 TOF "找到敌人"的最小距离大（两者是独立概念，
 * 但量级上必须是"舵机门限 > 敌人近距门限"，否则说明参数调反了，直接编译报错提醒） */
#if (SHOVEL_DETECT_MAX_MM <= TOF200C_ENEMY_MIN_DISTANCE_MM)
#error "SHOVEL_DETECT_MAX_MM must be greater than TOF200C_ENEMY_MIN_DISTANCE_MM"
#endif

/* 目标脉宽（单位 tick，1 tick = 10us），供中断使用；停止时为 1.5ms 停止位 */
static volatile uint16_t servo_pulse_left = SERVO_STOP_PULSE;
static volatile uint16_t servo_pulse_right = SERVO_STOP_PULSE;

/* 当前 20ms 周期内的 tick 计数 */
static volatile uint16_t servo_tick_count = 0u;

/* 当前引脚电平，只在需要翻转时才写 GPIO，减少中断里的开销 */
static uint8_t servo_level_left = 0u;
static uint8_t servo_level_right = 0u;

/* 上一次真正生效的左右轮速度（-100~+100），供串口调试打印 */
static volatile int8_t servo_speed_left_out = 0;
static volatile int8_t servo_speed_right_out = 0;

/*
 * 左轮：速度 > 0 时 1.5ms -> 1.7ms，速度 < 0 时 1.5ms -> 1.3ms；
 * 速度 == 0 时返回 SERVO_STOP_PULSE，即持续输出 1.5ms 停止位
 */
static uint16_t servo_speed_to_pulse_left(int8_t speed)
{
  int16_t offset;

  if (speed == 0)
  {
    return SERVO_STOP_PULSE;
  }

  offset = ((int16_t)speed * (int16_t)SERVO_FULL_OFFSET_TICKS) / 100;
  if (offset == 0)
  {
    /* 速度不为 0 时至少偏 1 tick，避免落在停止位附近没有反应 */
    offset = (speed > 0) ? 1 : -1;
  }

  return (uint16_t)((int16_t)SERVO_NEUTRAL_TICKS + offset);
}

/*
 * 右轮：与左轮对装，方向镜像；速度 == 0 时同样返回停止位脉宽
 */
static uint16_t servo_speed_to_pulse_right(int8_t speed)
{
  int16_t offset;

  if (speed == 0)
  {
    return SERVO_STOP_PULSE;
  }

  offset = ((int16_t)speed * (int16_t)SERVO_FULL_OFFSET_TICKS) / 100;
  if (offset == 0)
  {
    offset = (speed > 0) ? 1 : -1;
  }

  return (uint16_t)((int16_t)SERVO_NEUTRAL_TICKS - offset);
}

/* 初始化：两路引脚拉低、目标脉宽为停止位，启动 TIM2 更新中断 */
void servo_init(void)
{
  servo_tick_count = 0u;
  servo_pulse_left = SERVO_STOP_PULSE;
  servo_pulse_right = SERVO_STOP_PULSE;
  servo_level_left = 0u;
  servo_level_right = 0u;

  HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_RESET);

  HAL_TIM_Base_Start_IT(&htim2);
}

/*
 * 设置左右轮速度
 * @param speed_left  左轮速度：-SERVO_SPEED_MAX ~ +SERVO_SPEED_MAX，其中 ±100 为常规全速，
 *                    ±120 只给"车头出界原地转 180°"这种需要更快的场合用
 * @param speed_right 右轮速度：同上
 */
void servo_speed_set(int8_t speed_left, int8_t speed_right)
{
#if (WHEEL_DISABLE != 0)
  /* 轮子关闭：任何速度都按停止位处理，两路都不输出脉宽 */
  (void)speed_left;
  (void)speed_right;
  servo_pulse_left = SERVO_STOP_PULSE;
  servo_pulse_right = SERVO_STOP_PULSE;
  servo_speed_left_out = 0;
  servo_speed_right_out = 0;
#else
  if (speed_left > SERVO_SPEED_MAX)
  {
    speed_left = SERVO_SPEED_MAX;
  }
  else if (speed_left < -SERVO_SPEED_MAX)
  {
    speed_left = -SERVO_SPEED_MAX;
  }

  if (speed_right > SERVO_SPEED_MAX)
  {
    speed_right = SERVO_SPEED_MAX;
  }
  else if (speed_right < -SERVO_SPEED_MAX)
  {
    speed_right = -SERVO_SPEED_MAX;
  }

  servo_speed_left_out = speed_left;
  servo_speed_right_out = speed_right;

  servo_pulse_left = servo_speed_to_pulse_left(speed_left);
  servo_pulse_right = servo_speed_to_pulse_right(speed_right);
#endif
}

/* 读取上一次真正生效的左右轮速度，供调试打印 */
void servo_get_speed(int8_t *speed_left, int8_t *speed_right)
{
  if (speed_left != NULL)
  {
    *speed_left = servo_speed_left_out;
  }
  if (speed_right != NULL)
  {
    *speed_right = servo_speed_right_out;
  }
}

/*
 * TIM2 更新中断：每 10us 一次，20ms 一周期共 2000 tick
 * 两路各自在本周期前 pulse 个 tick 保持高电平，其余时间低电平；
 * 速度为 0 时 pulse 就是 1.5ms 停止位，轮子保持停转
 */
void servo_tick(void)
{
  uint16_t tick = servo_tick_count;

  if (tick < servo_pulse_left)
  {
    if (servo_level_left == 0u)
    {
      servo_level_left = 1u;
      HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_SET);
    }
  }
  else
  {
    if (servo_level_left != 0u)
    {
      servo_level_left = 0u;
      HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_RESET);
    }
  }

  if (tick < servo_pulse_right)
  {
    if (servo_level_right == 0u)
    {
      servo_level_right = 1u;
      HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_SET);
    }
  }
  else
  {
    if (servo_level_right != 0u)
    {
      servo_level_right = 0u;
      HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_RESET);
    }
  }

  tick++;
  if (tick >= SERVO_PERIOD_TICKS)
  {
    tick = 0u;
  }
  servo_tick_count = tick;
}

/*
 * 铲子舵机（TIM8_CH1 / PC6，硬件 PWM）
 *
 * TIM8 由 CubeMX 配置：PSC=72-1、ARR=20000-1 -> 1 tick = 1us，周期 20ms(50Hz)。
 * 直接用 CCR1 给脉宽(us)：1950 = 放下，1500 = 抬起，不做角度换算。
 */
void servo_shovel_init(void)
{
  /* 先把比较值设成放下位置，避免启动瞬间输出 0% 占空比把舵机拉到一端 */
  htim8.Instance->CCR1 = SHOVEL_CCR_DOWN;
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
}

/*
 * 铲子只看正前方那一路（TOF3，索引 2，0°）：测距有效（range_status == 0）且
 * 距离 < SHOVEL_DETECT_MAX_MM 就算"正前方有目标"。
 * 这里用的是原始测距，不用 enemy_found：舵机的触发范围与 TOF 的"找到敌人"范围相互独立。
 */

/* 正前方要连续检测到目标多久才抬铲（ms），滤掉偶发的一两帧误检 */
#define SHOVEL_DETECT_HOLD_MS   300U

/* 抬起后保持多久自动放下（ms）：舵机本身转速固定，这个时间决定抬到位没有 */
#define SHOVEL_UP_HOLD_MS       150U

/* 放下后先等舵机走回放下位置的时间（ms）：这段时间不累计检测，上一次抬放没结束就不开始下一次 */
#define SHOVEL_DOWN_SETTLE_MS   150U

/*
 * 连续这么久（ms）不满足"抬铲条件"就暂停自动抬铲（把铲子放回去、不再重复抬放），
 * 必须重新连续满足检测条件 SHOVEL_DETECT_HOLD_MS 才恢复。
 * 注意这里的"条件"指正前方测距的抬铲判据，和 TOF 的"找到敌人"是两回事。
 */
#define SHOVEL_AUTO_OFF_MS      2000U

/*
 * 铲子动作速度（0~100，越大越快）：
 *   速度 = 整段行程用多久走完，速度 100 约 100ms、50 约 200ms、70 约 143ms。
 *   控制周期固定 20ms，所以"每周期走多少"= 行程 × 速度 /(100 × SHOVEL_SPEED_DIV)。
 * 抬铲、放铲都跑满 100（各约 100ms 到位）。
 */
#define SHOVEL_UP_SPEED         100U
#define SHOVEL_DOWN_SPEED       100U

/* 速度→每周期步长的换算基准：速度 100 时整段行程约 100ms（5 个控制周期） */
#define SHOVEL_SPEED_DIV        5U

/* 状态机调用周期（ms），与 attackTask 的 osDelay(20) 保持一致 */
#define SHOVEL_TASK_PERIOD_MS   20U

/* 铲子状态：1=已抬起，0=放下 */
static uint8_t shovel_up = 0U;

/* 1=刚放下、正在回位，期间不累计检测（保证上一次抬放做完再开始下一次） */
static uint8_t shovel_settle = 0U;

/* 状态机计时（ms）：回位时是"还要回位多久"，检测时是"已连续检测到多久"，抬起时是"还要保持多久" */
static uint16_t shovel_timer_ms = 0U;

/* 1=自动抬铲已暂停（长时间不满足抬铲条件），要重新连续满足检测条件才恢复 */
static uint8_t shovel_auto_off = 0U;

/* 已连续不满足抬铲条件的时间（ms），到 SHOVEL_AUTO_OFF_MS 触发暂停 */
static uint16_t shovel_no_cond_ms = 0U;

/* 当前真正写进 CCR1 的脉宽（us）和要走到目标脉宽：两者不同时按速度逐周期逼近，用来控制动作快慢 */
static uint16_t shovel_ccr_now = SHOVEL_CCR_DOWN;
static uint16_t shovel_ccr_target = SHOVEL_CCR_DOWN;

/*
 * 把 CCR1 往目标脉宽推进一步（attackTask 每 20ms 调一次）：
 * 抬铲用 SHOVEL_UP_SPEED、放铲用 SHOVEL_DOWN_SPEED，步长按整段行程的百分比算
 */
static void shovel_ramp_step(void)
{
  uint16_t travel;
  uint16_t step;
  uint8_t speed_percent;

  if (shovel_ccr_now == shovel_ccr_target)
  {
    return;
  }

  travel = (SHOVEL_CCR_DOWN > SHOVEL_CCR_UP)
             ? (uint16_t)(SHOVEL_CCR_DOWN - SHOVEL_CCR_UP)
             : (uint16_t)(SHOVEL_CCR_UP - SHOVEL_CCR_DOWN);

  speed_percent = (shovel_ccr_target > shovel_ccr_now) ? SHOVEL_DOWN_SPEED : SHOVEL_UP_SPEED;

  step = (uint16_t)(((uint32_t)travel * (uint32_t)speed_percent) /
                    (100U * (uint32_t)SHOVEL_SPEED_DIV));
  if (step == 0U)
  {
    step = 1U;
  }

  if (shovel_ccr_target > shovel_ccr_now)
  {
    if ((uint16_t)(shovel_ccr_target - shovel_ccr_now) <= step)
    {
      shovel_ccr_now = shovel_ccr_target;
    }
    else
    {
      shovel_ccr_now = (uint16_t)(shovel_ccr_now + step);
    }
  }
  else
  {
    if ((uint16_t)(shovel_ccr_now - shovel_ccr_target) <= step)
    {
      shovel_ccr_now = shovel_ccr_target;
    }
    else
    {
      shovel_ccr_now = (uint16_t)(shovel_ccr_now - step);
    }
  }

  htim8.Instance->CCR1 = shovel_ccr_now;
}

/*
 * 铲子动作状态机，attackTask 每 20ms 调用一次：
 *   正前方连续检测到 SHOVEL_DETECT_HOLD_MS -> 抬起(CCR1=1500)
 *   保持 SHOVEL_UP_HOLD_MS -> 放下(CCR1=1900)
 *   回位 SHOVEL_DOWN_SETTLE_MS（这段时间不累计检测）-> 回到检测
 *   连续 SHOVEL_AUTO_OFF_MS 不满足抬铲条件 -> 暂停自动抬铲并放回，重新连续满足才恢复
 * 只要正前方一直检测到目标，就按上面的节奏一直抬放；目标消失后停在放下位置。
 * 全程不做角度换算，只设目标脉宽；实际 CCR1 由 shovel_ramp_step() 按抬铲/放铲各自的速度逼近目标。
 */
void servo_angle_update(void)
{
  uint8_t front_found;

  /* 只看 TOF3（索引 2，正前方 0°）：本次测量有效，且距离落在
   * (TOF200C_ENEMY_MIN_DISTANCE_MM, SHOVEL_DETECT_MAX_MM) 这个区间内才允许抬 */
  front_found = 0U;
  if ((tof200c_enemy_info[2].range_status == 0U) &&
      (tof200c_enemy_info[2].distance_mm > TOF200C_ENEMY_MIN_DISTANCE_MM) &&
      (tof200c_enemy_info[2].distance_mm < SHOVEL_DETECT_MAX_MM))
  {
    front_found = 1U;
  }

  /* 统计"连续多久不满足抬铲条件"：连续 SHOVEL_AUTO_OFF_MS 不满足就暂停自动抬铲，
   * 并把铲子放回放下位置（长时间没目标时不让它一直武装着等） */
  if (front_found != 0U)
  {
    shovel_no_cond_ms = 0U;
  }
  else if (shovel_no_cond_ms < SHOVEL_AUTO_OFF_MS)
  {
    shovel_no_cond_ms += SHOVEL_TASK_PERIOD_MS;
    if (shovel_no_cond_ms >= SHOVEL_AUTO_OFF_MS)
    {
      shovel_no_cond_ms = SHOVEL_AUTO_OFF_MS;

      if (shovel_auto_off == 0U)
      {
        shovel_auto_off = 1U;
        shovel_up = 0U;
        shovel_settle = 0U;
        shovel_ccr_target = SHOVEL_CCR_DOWN;
        shovel_timer_ms = 0U;
      }
    }
  }

  if (shovel_auto_off != 0U)
  {
    /* 暂停期间：连续满足抬铲条件达 SHOVEL_DETECT_HOLD_MS 才恢复，并且这一帧就抬起 */
    if (front_found != 0U)
    {
      if (shovel_timer_ms < SHOVEL_DETECT_HOLD_MS)
      {
        shovel_timer_ms += SHOVEL_TASK_PERIOD_MS;
      }

      if (shovel_timer_ms >= SHOVEL_DETECT_HOLD_MS)
      {
        shovel_auto_off = 0U;
        shovel_no_cond_ms = 0U;
        shovel_ccr_target = SHOVEL_CCR_UP;
        shovel_timer_ms = SHOVEL_UP_HOLD_MS;
        shovel_up = 1U;
      }
    }
    else
    {
      shovel_timer_ms = 0U;
    }

    /* 暂停中也可能正在把铲子往放下位置动，ramp 照常走 */
    shovel_ramp_step();
    return;
  }

  if (shovel_up != 0U)
  {
    /* 抬起状态：先等抬到位（CCR1 到达抬起目标），到位后才开始计保持时间，然后自动放下 */
    if (shovel_ccr_now == shovel_ccr_target)
    {
      if (shovel_timer_ms > SHOVEL_TASK_PERIOD_MS)
      {
        shovel_timer_ms -= SHOVEL_TASK_PERIOD_MS;
      }
      else
      {
        shovel_ccr_target = SHOVEL_CCR_DOWN;
        shovel_timer_ms = SHOVEL_DOWN_SETTLE_MS;
        shovel_up = 0U;
        shovel_settle = 1U;
      }
    }
  }
  else if (shovel_settle != 0U)
  {
    /* 正在回位：上一次抬放还没结束，这期间不累计检测，也不允许开始下一次 */
    if (shovel_timer_ms > SHOVEL_TASK_PERIOD_MS)
    {
      shovel_timer_ms -= SHOVEL_TASK_PERIOD_MS;
    }
    else
    {
      shovel_timer_ms = 0U;
      shovel_settle = 0U;
    }
  }
  else
  {
    /* 放下且已回位：正前方连续检测到一段时间就抬 */
    if (front_found != 0U)
    {
      if (shovel_timer_ms < SHOVEL_DETECT_HOLD_MS)
      {
        shovel_timer_ms += SHOVEL_TASK_PERIOD_MS;
      }

      if (shovel_timer_ms >= SHOVEL_DETECT_HOLD_MS)
      {
        shovel_ccr_target = SHOVEL_CCR_UP;
        shovel_timer_ms = SHOVEL_UP_HOLD_MS;
        shovel_up = 1U;
      }
    }
    else
    {
      shovel_timer_ms = 0U;
    }
  }

  /* 按抬铲/放铲各自的速度把 CCR1 往目标脉宽推进一步（不是瞬间跳到位） */
  shovel_ramp_step();
}

