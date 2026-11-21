#include "app_attack.h"
#include "app_guide.h"
#include "../Drv/drv_follow.h"
#include "../Drv/drv_servo.h"

#include <math.h>

/* 蜂鸣器 BEEP(PB1)：高电平有效，输出高电平就响；默认常关 */
#define BEEP_ON()              HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_SET)
#define BEEP_OFF()             HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_RESET)

/*
 * 参与追踪（方位角拟合 + 轮子控制）和蜂鸣器的路数掩码：
 *   bit0=TOF1、bit1=TOF2、bit3=TOF4、bit4=TOF5。
 * TOF3(bit2) 不参与——这一路明明没东西也报 0~100，会把方位角带偏、也会误触发蜂鸣器。
 * 以后让 5 路全部参与时，改成 0x1FU 即可。
 */
#define USED_SENSOR_MASK       0x1FU

/*
 * 直行基准速度（-100~100）
 * 注意：速度决定脉宽偏离 1.5ms 的量，速度 30 只偏 60us，可能落在舵机死区里转不动，
 *       所以这里用 60，对应 1.62ms 的脉宽，轮子能明显转起来，需要更慢时往下调
 */
#define TRACK_SPEED            60

/* 转弯速度 */
#define TRACK_TURN_SPEED       30

/* 还没识别到过敌人时的直行搜索速度 */
#define TRACK_FORWARD_SPEED    40

/* 识别到过敌人又丢失后，原地旋转搜索的速度 */
#define TRACK_PATROL_SPEED     25

/* 方位角绝对值小于该值就认为已经对准，直行 */
#define TRACK_STRAIGHT_BAND_DEG 10.0f

#define TRACK_PI_F             3.14159265f
#define TRACK_DEG_TO_RAD       (TRACK_PI_F / 180.0f)

/*
 * 旋转速度固定为 TRACK_TURN_SPEED，按方位角改的是“这一次旋转维持多久”：
 *   方位角越大转得越久（TRACK_TURN_MS_PER_DEG 毫秒/度），
 *   转满时间就停下 TRACK_TURN_REST_MS，让测距刷新后再决定下一段。
 * 好处：小角度不会因为速度太低落进舵机死区，也不会一路转过头来回摆。
 */
#define TRACK_TURN_MS_PER_DEG  3U     /* 每 1 度方位角对应的旋转维持时间（ms） */
#define TRACK_TURN_MS_MIN      40U    /* 单次旋转最短维持时间（ms） */
#define TRACK_TURN_MS_MAX      600U   /* 单次旋转最长维持时间（ms） */
#define TRACK_TURN_REST_MS     150U   /* 一次旋转结束后先停多久（ms），等车体停稳+测距刷新 */
#define TRACK_TASK_PERIOD_MS   20U    /* attackTask 循环周期（ms），与 osDelay(20) 一致 */

/*
 * 测试开关：
 *   1 = 只测灰度出界，不做测距寻敌（没压白时停车）
 *   0 = 正常：测距寻敌追踪 + 灰度出界应急
 */
#define TRACK_TEST_BOUNDARY_ONLY  1

/*
 * ===== 出场应急处理（最高优先级）=====
 * 车头前沿一组 B1~B8（从左到右 B8 B7 B6 B5 B4 B3 B2 B1，线阵），
 * 车头另一侧一组 F1、F2（F1 在左、F2 在右，单路）。
 * 全部按 白:1、黑:0 读；正常全黑，任何一路读到白就说明那一侧压出边界。
 * 处理（优先级最高，转完/走完才交回锁敌 enemy_track）：
 *   1) B1~B8 任一路读到白 → 原地快速旋转 BOUNDARY_SPIN_MS；
 *   2) 只有 F1/F2 读到白 → 原地快速旋转 BOUNDARY_FRONT_SPIN_MS（更短），
 *      转完再两轮全速直走 BOUNDARY_FRONT_FORWARD_MS。
 * 方向按"哪一侧压白"决定：压左侧就向右转，压右侧就向左转；
 * 分不出左右（8 路全白等）时默认向右转。前后两组不会同时识别到白色。
 */
#define BOUNDARY_SPIN_SPEED        100   /* 原地快速旋转速度（-100~100） */
#define BOUNDARY_SPIN_MS           250U  /* B1~B8 触发时原地旋转多久（ms） */
#define BOUNDARY_FRONT_SPIN_MS     80U   /* F1/F2 触发时原地旋转多久（ms），比线阵短 */
#define BOUNDARY_FORWARD_SPEED     100   /* 转完直走速度（-100~100） */
#define BOUNDARY_FRONT_FORWARD_MS  150U  /* F1/F2 触发转完后直走多久（ms） */

/* 清空追踪里未完成的旋转状态（定义在文件后面，出场应急接管轮子时调用） */
static void track_turn_state_reset(void);

/* 每路 B 灰度相对车体中心的横向权重：正=右侧，负=左侧（B1 最右，B8 最左） */
static const int8_t boundary_white_weight[8] = {
  4, 3, 2, 1, -1, -2, -3, -4
};

/* 单路灰度 F1（左）、F2（右）的横向权重 */
#define BOUNDARY_F1_WEIGHT      (-5)
#define BOUNDARY_F2_WEIGHT      (5)

/* 剩余原地旋转时间（ms）；>0 表示正在快速旋转 */
static uint16_t boundary_spin_ms_left = 0U;

/* 剩余直走时间（ms）；>0 表示正在全速直走 */
static uint16_t boundary_forward_ms_left = 0U;

/* 本次应急锁存的旋转方向：-1 往左转，+1 往右转 */
static int8_t boundary_spin_dir = 1;

/*
 * 把 B1~B8 当前电平读成位图：bit0=B1（最右）… bit7=B8（最左）。
 */
static uint8_t boundary_level_mask(void)
{
  uint8_t mask = 0U;

  if (B1 != 0U) { mask |= 0x01U; }
  if (B2 != 0U) { mask |= 0x02U; }
  if (B3 != 0U) { mask |= 0x04U; }
  if (B4 != 0U) { mask |= 0x08U; }
  if (B5 != 0U) { mask |= 0x10U; }
  if (B6 != 0U) { mask |= 0x20U; }
  if (B7 != 0U) { mask |= 0x40U; }
  if (B8 != 0U) { mask |= 0x80U; }

  return mask;
}

/*
 * 出场应急：任何一路灰度读到白 → 原地快速旋转（F1/F2 再加一小段直走），然后回去锁敌。
 * @retval 1：正在应急，调用方本周期不要做锁敌；0：没有压线，正常锁敌
 */
static uint8_t boundary_escape(void)
{
  uint8_t level_mask;
  uint8_t sensor_index;
  int16_t score;
  int8_t spin_speed;

  /* 旋转 + 直走都做完了才允许触发新的一次应急 */
  if ((boundary_spin_ms_left == 0U) && (boundary_forward_ms_left == 0U))
  {
    level_mask = boundary_level_mask();

    if ((level_mask == 0U) && (F1 == 0U) && (F2 == 0U))
    {
      return 0U;
    }

    /* 用加权和判断压白偏在哪一侧：正=右侧，负=左侧 */
    score = 0;
    for (sensor_index = 0U; sensor_index < 8U; sensor_index++)
    {
      if ((level_mask & (uint8_t)(1U << sensor_index)) != 0U)
      {
        score += (int16_t)boundary_white_weight[sensor_index];
      }
    }

    if (F1 != 0U)
    {
      score += (int16_t)BOUNDARY_F1_WEIGHT;
    }

    if (F2 != 0U)
    {
      score += (int16_t)BOUNDARY_F2_WEIGHT;
    }

    if (score > 0)
    {
      boundary_spin_dir = -1;   /* 右侧压白：往左转 */
    }
    else
    {
      boundary_spin_dir = 1;    /* 左侧压白 / 分不出左右：往右转 */
    }

    if (level_mask == 0U)
    {
      /* 只有 F1/F2 读到白：单路灰度、轻度出界，转短一点再直走一小段 */
      boundary_spin_ms_left = BOUNDARY_FRONT_SPIN_MS;
      boundary_forward_ms_left = BOUNDARY_FRONT_FORWARD_MS;
    }
    else
    {
      boundary_spin_ms_left = BOUNDARY_SPIN_MS;
      boundary_forward_ms_left = 0U;
    }

    track_turn_state_reset();
  }

  spin_speed = (int8_t)BOUNDARY_SPIN_SPEED;

  if (boundary_spin_ms_left > 0U)
  {
    /* 第一步：原地快速旋转，左右轮一正一反 */
    if (boundary_spin_dir < 0)
    {
      /* 往左转：左轮后退、右轮前进 */
      servo_speed_set((int8_t)(-spin_speed), spin_speed);
    }
    else
    {
      /* 往右转：左轮前进、右轮后退 */
      servo_speed_set(spin_speed, (int8_t)(-spin_speed));
    }

    if (boundary_spin_ms_left > TRACK_TASK_PERIOD_MS)
    {
      boundary_spin_ms_left -= TRACK_TASK_PERIOD_MS;
    }
    else
    {
      boundary_spin_ms_left = 0U;
    }

    return 1U;
  }

  /* 第二步：两轮同速全速直走一小段（只有 F1/F2 触发时才会走到这里） */
  servo_speed_set((int8_t)BOUNDARY_FORWARD_SPEED, (int8_t)BOUNDARY_FORWARD_SPEED);

  if (boundary_forward_ms_left > TRACK_TASK_PERIOD_MS)
  {
    boundary_forward_ms_left -= TRACK_TASK_PERIOD_MS;
  }
  else
  {
    boundary_forward_ms_left = 0U;
  }

  return 1U;
}

/*
 * 各路的安装方位角（单位：度），TOF1~TOF5 从左到右。
 * 单路测试模式（TOF200C_TEST_SENSOR = 1~5）下方位角没有意义，按 0 度（正前）算，
 * 免得一测到目标就按 -90 度原地左转。
 */
#if (TOF200C_TEST_SENSOR == 0U)
static const float tof_sensor_angle_deg[TOF200C_SENSOR_COUNT] = {
  -90.0f, -45.0f, 0.0f, 45.0f, 90.0f
};
#else
static const float tof_sensor_angle_deg[TOF200C_SENSOR_COUNT] = {
  0.0f
};
#endif

/* 敌人方位角（度）：-90 最左，0 正前，+90 最右；enemy_track() 里更新 */
volatile int16_t enemy_bearing_deg = 0;

/* 1：找到敌人，0：没找到 */
volatile uint8_t enemy_bearing_valid = 0U;

/* 0：还没识别到过敌人，1：识别到过；只置不清 */
static uint8_t track_enemy_seen = 0U;

/*
 * 按 USED_SENSOR_MASK 检查参与的路里有没有"找到敌人"。
 * @retval 1：有（蜂鸣器要响）；0：都没有
 */
static uint8_t beep_target_detected(void)
{
  uint8_t sensor_index;

  for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
  {
    if ((USED_SENSOR_MASK & (uint8_t)(1U << sensor_index)) == 0U)
    {
      continue;
    }

    if (tof200c_enemy_info[sensor_index].enemy_found != 0U)
    {
      return 1U;
    }
  }

  return 0U;
}

/*
 * 由参与追踪的那几路传感器（见 USED_SENSOR_MASK）的敌人信息拟合出大致方位角
 * 把每个"找到敌人"的传感器当成一个指向其安装方位的单位向量，
 * 按距离越近权重越大的方式加权求和，合成向量的方向就是敌人相对车头的方位角
 * （单位：度，正数表示偏右，负数表示偏左）。
 * @retval 1：找到敌人，*bearing_deg 为方位角；0：5 路都没找到敌人
 */
static uint8_t track_calc_bearing(float *bearing_deg)
{
  float sum_sin = 0.0f;
  float sum_cos = 0.0f;
  float sum_weight = 0.0f;
  uint8_t sensor_index;

  for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
  {
    float angle;
    float weight;

    /* 不参与追踪的路（比如 TOF3）直接跳过，见 USED_SENSOR_MASK */
    if ((USED_SENSOR_MASK & (uint8_t)(1U << sensor_index)) == 0U)
    {
      continue;
    }

    if (tof200c_enemy_info[sensor_index].enemy_found == 0U)
    {
      continue;
    }

    /* 距离越近权重越大（越近的传感器越可信） */
    weight = (float)(TOF200C_ENEMY_MAX_DISTANCE_MM - tof200c_enemy_info[sensor_index].distance_mm);
    if (weight < 1.0f)
    {
      weight = 1.0f;
    }

    angle = tof_sensor_angle_deg[sensor_index] * TRACK_DEG_TO_RAD;
    sum_sin += weight * sinf(angle);
    sum_cos += weight * cosf(angle);
    sum_weight += weight;
  }

  if (sum_weight <= 0.0f)
  {
    return 0U;
  }

  *bearing_deg = atan2f(sum_sin, sum_cos) / TRACK_DEG_TO_RAD;
  return 1U;
}

/*
 * 根据敌人方位角驱动轮子：
 *   方位角偏右 -> 左轮正转、右轮反转，原地右转
 *   方位角偏左 -> 右轮正转、左轮反转，原地左转
 *   已经对准   -> 两轮同速直行
 *   没找到敌人 -> 没识别到过就直行找目标，识别过又丢失就原地旋转搜索
 * 方位角同时发布到 enemy_bearing_deg / enemy_bearing_valid，供串口打印
 */
/* 剩余旋转维持时间（ms），>0 表示正在旋转 */
static uint16_t track_turn_hold_ms_left = 0U;

/* 一次旋转结束后的静止时间（ms），等测距刷新后再判断 */
static uint16_t track_turn_rest_ms_left = 0U;

/* 旋转方向：+1 右转（左轮正转、右轮反转），-1 左转，0 不转 */
static int8_t track_turn_dir = 0;

/* 清空追踪里未完成的旋转状态（出场应急接管轮子时调用） */
static void track_turn_state_reset(void)
{
  track_turn_hold_ms_left = 0U;
  track_turn_rest_ms_left = 0U;
  track_turn_dir = 0;
}

/*
 * 按方位角绝对值算这一次旋转要维持多久：
 *   |角度| 越大转得越久（|角度| * TRACK_TURN_MS_PER_DEG），
 *   并夹在 TRACK_TURN_MS_MIN ~ TRACK_TURN_MS_MAX 之间。
 * @param angle_deg 敌人方位角（带符号，-90~+90），只用到绝对值
 * @retval 旋转维持时间（ms）
 */
static uint16_t track_turn_hold_time(float angle_deg)
{
  float abs_angle = fabsf(angle_deg);
  float hold_ms = abs_angle * (float)TRACK_TURN_MS_PER_DEG;

  if (hold_ms < (float)TRACK_TURN_MS_MIN)
  {
    hold_ms = (float)TRACK_TURN_MS_MIN;
  }
  if (hold_ms > (float)TRACK_TURN_MS_MAX)
  {
    hold_ms = (float)TRACK_TURN_MS_MAX;
  }
  return (uint16_t)hold_ms;
}

void enemy_track(void)
{
  float bearing_deg;

  /* 蜂鸣器和方位角拟合用同一组路（USED_SENSOR_MASK，TOF3 不参与） */
  if (beep_target_detected() != 0U)
  {
    BEEP_ON();
  }
  else
  {
    BEEP_OFF();
  }

  if (track_calc_bearing(&bearing_deg) == 0U)
  {
    enemy_bearing_valid = 0U;
    enemy_bearing_deg = 0;

    track_turn_hold_ms_left = 0U;
    track_turn_rest_ms_left = 0U;
    track_turn_dir = 0;

    if (track_enemy_seen == 0U)
    {
      /* 还没识别到过敌人：先直行找目标 */
      servo_speed_set((int8_t)TRACK_FORWARD_SPEED, (int8_t)TRACK_FORWARD_SPEED);
    }
    else
    {
      /* 识别过敌人、现在丢失了：原地旋转搜索 */
      servo_speed_set((int8_t)TRACK_PATROL_SPEED, (int8_t)(-TRACK_PATROL_SPEED));
    }
    return;
  }

  /* 识别到敌人了，记住状态：以后再丢失目标就改成原地旋转 */
  track_enemy_seen = 1U;

  /* 方位角四舍五入到整数度，方便串口看 */
  if (bearing_deg >= 0.0f)
  {
    enemy_bearing_deg = (int16_t)(bearing_deg + 0.5f);
  }
  else
  {
    enemy_bearing_deg = (int16_t)(bearing_deg - 0.5f);
  }
  enemy_bearing_valid = 1U;

  if ((bearing_deg <= TRACK_STRAIGHT_BAND_DEG) &&
      (bearing_deg >= -TRACK_STRAIGHT_BAND_DEG))
  {
    /* 已经对准：清掉旋转状态，两轮同速直行 */
    track_turn_hold_ms_left = 0U;
    track_turn_rest_ms_left = 0U;
    track_turn_dir = 0;
    servo_speed_set((int8_t)TRACK_SPEED, (int8_t)TRACK_SPEED);
    return;
  }

  if (track_turn_hold_ms_left > 0U)
  {
    /* 正在旋转：速度固定，按剩余的维持时间继续转 */
    if (track_turn_hold_ms_left > TRACK_TASK_PERIOD_MS)
    {
      track_turn_hold_ms_left -= TRACK_TASK_PERIOD_MS;

      if (track_turn_dir > 0)
      {
        servo_speed_set((int8_t)TRACK_TURN_SPEED, (int8_t)(-TRACK_TURN_SPEED));
      }
      else
      {
        servo_speed_set((int8_t)(-TRACK_TURN_SPEED), (int8_t)TRACK_TURN_SPEED);
      }
    }
    else
    {
      /* 这一段转完了：先停住，等测距刷新 */
      track_turn_hold_ms_left = 0U;
      track_turn_rest_ms_left = TRACK_TURN_REST_MS;
      servo_speed_set((int8_t)0, (int8_t)0);
    }
    return;
  }

  if (track_turn_rest_ms_left > 0U)
  {
    /* 两段旋转之间的静止时间：轮子先停，让测距拿到新值 */
    if (track_turn_rest_ms_left > TRACK_TASK_PERIOD_MS)
    {
      track_turn_rest_ms_left -= TRACK_TASK_PERIOD_MS;
    }
    else
    {
      track_turn_rest_ms_left = 0U;
    }
    servo_speed_set((int8_t)0, (int8_t)0);
    return;
  }

  /* 开始新的一段旋转：方位角越大维持越久，速度固定为 TRACK_TURN_SPEED */
  track_turn_dir = (bearing_deg > 0.0f) ? (int8_t)1 : (int8_t)-1;
  track_turn_hold_ms_left = track_turn_hold_time(bearing_deg);

  if (track_turn_dir > 0)
  {
    /* 敌人在右侧：左轮正转、右轮反转，原地右转 */
    servo_speed_set((int8_t)TRACK_TURN_SPEED, (int8_t)(-TRACK_TURN_SPEED));
  }
  else
  {
    /* 敌人在左侧：右轮正转、左轮反转，原地左转 */
    servo_speed_set((int8_t)(-TRACK_TURN_SPEED), (int8_t)TRACK_TURN_SPEED);
  }
}

void attackTask(void const * argument)
{
  (void)argument;

  /* 上电后先把蜂鸣器关掉，避免一直响 */
  BEEP_OFF();

  for(;;)
  {
    /* 读取 8 路灰度：白=1、黑=0，正常全 0 */
    follow();

    /* 出场应急优先级最高：压白时先转回界内并全速前冲，不做追踪 */
    if (boundary_escape() == 0U)
    {
#if (TRACK_TEST_BOUNDARY_ONLY == 0)
      /* 5 路测距拟合敌人方位并驱动轮子追踪 */
      enemy_track();
#else
      /* 测试模式：没有压白就停车，只看灰度出界时的修正动作 */
      servo_speed_set((int8_t)0, (int8_t)0);
#endif
    }

    osDelay(20U);
  }
}
