#include "app_attack.h"
#include "app_guide.h"
#include "app_config.h"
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
 *       所以这里用 90，对应 1.86ms 的脉宽，轮子能明显转起来，需要更慢时往下调
 */
#define TRACK_SPEED            90

/* 转向速度：两轮一正一反原地转向时用的速度（-100~100） */
#define TRACK_TURN_SPEED       90

/*
 * 多路同时看到敌人时的转向速度：
 *   只有最左（TOF1）或最右（TOF5）那一路单独看到敌人 -> 角度约 ±90°，用 TRACK_TURN_SPEED 快转；
 *   多路同时看到（拟合约 ±45°）或只有中间那几路看到 -> 角度小，用这个慢速转，避免转过头。
 */
#define TRACK_TURN_SPEED_FUSED 50

/* 还没识别到过敌人时的直行搜索速度 */
#define TRACK_FORWARD_SPEED    40

/*
 * 识别到过敌人又丢失后的原地旋转搜索：
 * 速度 = TRACK_PATROL_AMPLITUDE * |sin(相位)|，方向固定（左轮正、右轮反），
 * 即转速按正弦脉动（0 → 25 → 0 → 25……），比恒速更容易重新扫到目标。
 * 相位按 TRACK_PATROL_PERIOD_MS 走完一整个正弦周期。
 */
#define TRACK_PATROL_AMPLITUDE 25.0f
#define TRACK_PATROL_PERIOD_MS 1000U

/* 方位角绝对值小于该值就认为已经对准，直行；否则两轮一正一反原地转向 */
#define TRACK_STRAIGHT_BAND_DEG 10.0f

#define TRACK_PI_F             3.14159265f
#define TRACK_DEG_TO_RAD       (TRACK_PI_F / 180.0f)

/*
 * 转向：两轮一正一反原地转（朝敌人那一侧），速度固定 TRACK_TURN_SPEED，
 * 按方位角改的是“这一段转向维持多久”：
 *   方位角越大转得越久（TRACK_TURN_MS_PER_DEG 毫秒/度），
 *   一旦转满时间就立刻按最新方位角决定下一段，中间不停车（避免一顿一顿）。
 * 好处：转向速度固定不会落进舵机死区，也不会一路转过头来回摆。
 */
#define TRACK_TURN_MS_PER_DEG  3U     /* 每 1 度方位角对应的旋转维持时间（ms） */
#define TRACK_TURN_MS_MIN      40U    /* 单次旋转最短维持时间（ms） */
#define TRACK_TURN_MS_MAX      600U   /* 单次旋转最长维持时间（ms） */
#define TRACK_TURN_TIME_SCALE  0.9f   /* 左右转时间整体缩放：0.9 = 比原来减小 10% */
#define TRACK_TASK_PERIOD_MS   20U    /* attackTask 循环周期（ms），与 osDelay(20) 一致 */

/* 寻敌总开关 TRACK_DISABLE 在 app_config.h 里统一配置 */

/*
 * ===== 出场应急处理（最高优先级）=====
 * 车尾一组 B1~B8（车头朝前时，从左往右依次是 B8 B7 B6 B5 B4 B3 B2 B1，线阵），
 * 车头一组 F1、F2（F1 在左、F2 在右，单路）。
 * 全部按 白:1、黑:0 读；正常全黑，任何一路读到白就说明那一侧压出边界。
 * 处理（优先级最高，转完/走完才交回锁敌 enemy_track）：
 *   1) B1~B8 任一路读到白 → 原地快速旋转 BOUNDARY_SPIN_MS，转完往前直走一段；
 *   2) 只有 F1/F2 读到白 → 直接往后退一段（BOUNDARY_FRONT_FORWARD_MS），
 *      退完原地旋转 BOUNDARY_FRONT_TURN_MS（车头转 180°），
 *      最后再往前走一段（BOUNDARY_FRONT_ADVANCE_MS）彻底离开边界。
 *   车尾压白向前走、车头压白向后倒，都是让压白的那一头缩回界内；
 *   车头倒完再转 180°，让车头朝回场内。
 * 方向按"哪一侧压白"决定：压左侧就向右转，压右侧就向左转；
 * 分不出左右（8 路全白等）时沿用上一次的有效方向，不再固定往右转。
 * 前后两组不会同时识别到白色。
 *
 * 全部动作结束当帧就重新判断：还压白就按同一方向继续做，不再停下等待；
 * 只有回到全黑才把轮子交回锁敌，避免"转—走—停—转"的停顿。
 */
#define BOUNDARY_SPIN_SPEED        100   /* 原地快速旋转速度（-100~100） */
#define BOUNDARY_SPIN_MS           75U   /* B1~B8（车尾）触发时原地旋转多久（ms） */
#define BOUNDARY_FORWARD_SPEED     100   /* 转完直走速度（-100~100） */
#define BOUNDARY_FORWARD_MS        300U  /* 转完直走多久（ms） */

/* 车头压白时不先原地转，直接倒车：速度 80、时间 600ms */
#define BOUNDARY_FRONT_FORWARD_SPEED 80
#define BOUNDARY_FRONT_FORWARD_MS    600U

/* 车头压白：第二次原地旋转（转 180°）速度给大（跑满 100），时间相应减少保持角度不变 */
#define BOUNDARY_FRONT_TURN_SPEED    100
#define BOUNDARY_FRONT_TURN_MS       640U

/* 车头压白：转完 180° 再往前走一段，彻底离开边界 */
#define BOUNDARY_FRONT_ADVANCE_SPEED 80
#define BOUNDARY_FRONT_ADVANCE_MS    400U

/* 清空追踪里未完成的旋转状态（定义在文件后面，出场应急接管轮子时调用） */
static void track_turn_state_reset(void);

#if (BOUNDARY_DISABLE == 0)

/* 车尾每路 B 灰度相对车体中心的横向权重：正=右侧，负=左侧（B1 最右，B8 最左） */
static const int8_t boundary_white_weight[8] = {
  4, 3, 2, 1, -1, -2, -3, -4
};

/* 单路灰度 F1（左）、F2（右）的横向权重 */
#define BOUNDARY_F1_WEIGHT      (-5)
#define BOUNDARY_F2_WEIGHT      (5)

/* 剩余原地旋转时间（ms）；>0 表示正在快速旋转 */
static uint16_t boundary_spin_ms_left = 0U;

/* 剩余直走时间（ms）；>0 表示正在直走/倒车 */
static uint16_t boundary_forward_ms_left = 0U;

/* 直走段的行驶方向：+1 = 往前走（车尾压白），-1 = 往后退（车头压白） */
static int8_t boundary_drive_dir = 1;

/* 直走段的速度绝对值：车尾 100，车头倒车 80 */
static int8_t boundary_drive_speed = 1;

/* 车头压白时，倒车后还要原地转 180° 的剩余时间（ms）；0 = 没有这个动作 */
static uint16_t boundary_turn180_ms_left = 0U;

/* 车头压白时，转完 180° 还要往前走的剩余时间（ms）；0 = 没有这个动作 */
static uint16_t boundary_advance_ms_left = 0U;

/* 本次应急锁存的旋转方向：-1 往左转，+1 往右转 */
static int8_t boundary_spin_dir = 1;

/* 上一次有效的转向方向：-1 往左转，+1 往右转；全白分不出左右时沿用 */
static int8_t boundary_last_dir = 1;

/*
 * 把车尾 B1~B8 当前电平读成位图：bit0=B1（最右）… bit7=B8（最左）。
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
  int8_t turn_speed;

  /* 旋转 + 直走（+ 车头倒完转 180° + 再往前走）都做完了才允许触发新的一次应急；
   * 全部结束当帧就重新判断，还压白就按同一方向继续做，不停下等待 */
  if ((boundary_spin_ms_left == 0U) && (boundary_forward_ms_left == 0U) &&
      (boundary_turn180_ms_left == 0U) && (boundary_advance_ms_left == 0U))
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
    else if (score < 0)
    {
      boundary_spin_dir = 1;    /* 左侧压白：往右转 */
    }
    else
    {
      boundary_spin_dir = boundary_last_dir;   /* 分不出左右（全白等）：沿用上次方向 */
    }

    boundary_last_dir = boundary_spin_dir;

    if (level_mask == 0U)
    {
      /* 只有 F1/F2 读到白：车头压出边界，不先原地转，直接往后退（600ms、速度 80），
       * 退完再原地转 180°，最后再往前走一段 */
      boundary_spin_ms_left = 0U;
      boundary_drive_dir = -1;
      boundary_drive_speed = (int8_t)BOUNDARY_FRONT_FORWARD_SPEED;
      boundary_forward_ms_left = BOUNDARY_FRONT_FORWARD_MS;
      boundary_turn180_ms_left = BOUNDARY_FRONT_TURN_MS;
      boundary_advance_ms_left = BOUNDARY_FRONT_ADVANCE_MS;
    }
    else
    {
      /* B1~B8 有一路压白：车尾压出边界，原地旋转，转完往前走 */
      boundary_spin_ms_left = BOUNDARY_SPIN_MS;
      boundary_drive_dir = 1;
      boundary_drive_speed = (int8_t)BOUNDARY_FORWARD_SPEED;
      boundary_forward_ms_left = BOUNDARY_FORWARD_MS;
      boundary_turn180_ms_left = 0U;
      boundary_advance_ms_left = 0U;
    }

    track_turn_state_reset();
  }

  spin_speed = (int8_t)BOUNDARY_SPIN_SPEED;
  turn_speed = (int8_t)BOUNDARY_FRONT_TURN_SPEED;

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

  if (boundary_forward_ms_left > 0U)
  {
    /* 第二步：两轮同速直走/倒车一小段脱离边界（车尾压白往前走，车头压白往后退） */
    servo_speed_set((int8_t)(boundary_drive_speed * boundary_drive_dir),
                    (int8_t)(boundary_drive_speed * boundary_drive_dir));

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

  if (boundary_turn180_ms_left > 0U)
  {
    /* 第三步（仅车头压白）：倒完再原地转 180°，让车头朝回场内；
     * 这一段用更大的速度（BOUNDARY_FRONT_TURN_SPEED），所以时间也相应缩短 */
    if (boundary_spin_dir < 0)
    {
      /* 往左转：左轮后退、右轮前进 */
      servo_speed_set((int8_t)(-turn_speed), turn_speed);
    }
    else
    {
      /* 往右转：左轮前进、右轮后退 */
      servo_speed_set(turn_speed, (int8_t)(-turn_speed));
    }

    if (boundary_turn180_ms_left > TRACK_TASK_PERIOD_MS)
    {
      boundary_turn180_ms_left -= TRACK_TASK_PERIOD_MS;
    }
    else
    {
      boundary_turn180_ms_left = 0U;
    }

    return 1U;
  }

  if (boundary_advance_ms_left > 0U)
  {
    /* 第四步（仅车头压白）：转完 180° 再往前走一段，彻底离开边界 */
    servo_speed_set((int8_t)BOUNDARY_FRONT_ADVANCE_SPEED,
                    (int8_t)BOUNDARY_FRONT_ADVANCE_SPEED);

    if (boundary_advance_ms_left > TRACK_TASK_PERIOD_MS)
    {
      boundary_advance_ms_left -= TRACK_TASK_PERIOD_MS;
    }
    else
    {
      boundary_advance_ms_left = 0U;
    }

    return 1U;
  }

  /* 走到这里说明没有任何动作在跑（正常应该在开头的闸门里就返回了） */
  return 0U;
}

#endif /* BOUNDARY_DISABLE == 0 */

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

/* 调试用：attackTask 循环次数，串口打印它就能判断 attack 任务到底有没有在跑 */
volatile uint32_t attack_loop_count = 0U;

/* 调试用：最近一次 boundary_escape() 的返回值（0=正常，1=正在压白出场应急） */
volatile uint8_t attack_escape_active = 0U;

/* 调试用：出界应急剩余旋转时间 / 剩余直走时间（ms），攻击任务每轮同步一次 */
volatile uint16_t attack_spin_ms_left = 0U;
volatile uint16_t attack_forward_ms_left = 0U;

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
 * 蜂鸣器随"当前是否找到敌人"实时更新。
 * 注意：与寻敌开关 TRACK_DISABLE 无关，attackTask 每一轮都调用，
 * 所以只测灰度出界的时候也能听到/看不到 BEEP 的动作。
 */
static void beep_update(void)
{
  if (beep_target_detected() != 0U)
  {
    BEEP_ON();
  }
  else
  {
    BEEP_OFF();
  }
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
 *   已经对准（|方位角| <= TRACK_STRAIGHT_BAND_DEG）-> 两轮同速直行
 *   否则 -> 两轮一正一反原地转向，把车头转向敌人那一侧
 *   没找到敌人 -> 没识别到过就直行找目标，识别过又丢失就正弦脉动原地搜索
 * 方位角同时发布到 enemy_bearing_deg / enemy_bearing_valid，供串口打印
 */
/* 剩余旋转维持时间（ms），>0 表示正在旋转 */
static uint16_t track_turn_hold_ms_left = 0U;

/* 旋转方向：+1 右转（左轮正转、右轮反转），-1 左转，0 不转 */
static int8_t track_turn_dir = 0;

/* 没找到敌人原地搜索的正弦相位（0 ~ TRACK_PATROL_PERIOD_MS） */
static uint16_t track_patrol_phase_ms = 0U;

/* 清空追踪里未完成的旋转状态（出场应急接管轮子时调用） */
static void track_turn_state_reset(void)
{
  track_turn_hold_ms_left = 0U;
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

  /* 左右转时间整体缩小（TRACK_TURN_TIME_SCALE = 0.9 -> 减小 10%） */
  hold_ms *= TRACK_TURN_TIME_SCALE;

  return (uint16_t)hold_ms;
}

/*
 * 本次转向该用多快的速度：
 *   只有最左（索引 0）或最右（索引 TOF200C_SENSOR_COUNT-1）那一路单独看到敌人
 *     -> 敌人基本在正侧方（约 ±90°），要转的角度大，用 TRACK_TURN_SPEED 快转；
 *   多路同时看到敌人（拟合约 ±45°），或只有中间那几路看到（单路 ±45°/0°）
 *     -> 要转的角度小，用 TRACK_TURN_SPEED_FUSED 慢转，免得一下转过头来回摆。
 * @retval 本轮转向速度（正数，方向由 track_turn_dir 决定）
 */
static int8_t track_turn_speed(void)
{
  uint8_t sensor_index;
  uint8_t found_count = 0U;
  uint8_t only_extreme = 1U;

  for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
  {
    /* 不参与追踪的路直接跳过，与 track_calc_bearing() 保持一致 */
    if ((USED_SENSOR_MASK & (uint8_t)(1U << sensor_index)) == 0U)
    {
      continue;
    }

    if (tof200c_enemy_info[sensor_index].enemy_found == 0U)
    {
      continue;
    }

    found_count++;

    if ((sensor_index != 0U) && (sensor_index != (TOF200C_SENSOR_COUNT - 1U)))
    {
      only_extreme = 0U;
    }
  }

  if ((found_count == 1U) && (only_extreme != 0U))
  {
    return (int8_t)TRACK_TURN_SPEED;
  }

  return (int8_t)TRACK_TURN_SPEED_FUSED;
}

void enemy_track(void)
{
  float bearing_deg;
  int8_t turn_speed;

  /* 蜂鸣器已由 attackTask 每轮用 beep_update() 更新（不再受测试开关影响），这里不再重复写 */

  if (track_calc_bearing(&bearing_deg) == 0U)
  {
    enemy_bearing_valid = 0U;
    enemy_bearing_deg = 0;

    track_turn_hold_ms_left = 0U;
    track_turn_dir = 0;

    if (track_enemy_seen == 0U)
    {
      /* 还没识别到过敌人：先直行找目标 */
      servo_speed_set((int8_t)TRACK_FORWARD_SPEED, (int8_t)TRACK_FORWARD_SPEED);
    }
    else
    {
      /* 识别过敌人、现在丢失了：原地旋转搜索，转速按正弦脉动 */
      float patrol_speed;
      float phase;

      track_patrol_phase_ms += TRACK_TASK_PERIOD_MS;
      if (track_patrol_phase_ms >= TRACK_PATROL_PERIOD_MS)
      {
        track_patrol_phase_ms -= TRACK_PATROL_PERIOD_MS;
      }

      phase = ((float)track_patrol_phase_ms / (float)TRACK_PATROL_PERIOD_MS) * (2.0f * TRACK_PI_F);
      patrol_speed = TRACK_PATROL_AMPLITUDE * fabsf(sinf(phase));

      servo_speed_set((int8_t)patrol_speed, (int8_t)(-patrol_speed));
    }
    return;
  }

  /* 识别到敌人了，记住状态：以后再丢失目标就改成原地旋转 */
  track_enemy_seen = 1U;
  track_patrol_phase_ms = 0U;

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

      /* 按本次识别到敌人的路数选速度：只有最左/最右单独看到 -> 快转；多路或中间路 -> 慢转 */
      turn_speed = track_turn_speed();

      if (track_turn_dir > 0)
      {
        /* 敌人偏右：左轮正转、右轮反转，车头向右转 */
        servo_speed_set(turn_speed, (int8_t)(-turn_speed));
      }
      else
      {
        /* 敌人偏左：右轮正转、左轮反转，车头向左转 */
        servo_speed_set((int8_t)(-turn_speed), turn_speed);
      }
      return;
    }

    /* 这一段转满了：不停车，本帧直接落到下面按最新方位角开始下一段 */
    track_turn_hold_ms_left = 0U;
  }

  /* 开始新的一段转向：两轮一正一反原地转，朝敌人那一侧 */
  track_turn_dir = (bearing_deg > 0.0f) ? (int8_t)1 : (int8_t)-1;
  track_turn_hold_ms_left = track_turn_hold_time(bearing_deg);

  /* 按本次识别到敌人的路数选速度：只有最左/最右单独看到 -> 快转；多路或中间路 -> 慢转 */
  turn_speed = track_turn_speed();

  if (track_turn_dir > 0)
  {
    /* 敌人偏右：左轮正转、右轮反转，车头向右转 */
    servo_speed_set(turn_speed, (int8_t)(-turn_speed));
  }
  else
  {
    /* 敌人偏左：右轮正转、左轮反转，车头向左转 */
    servo_speed_set((int8_t)(-turn_speed), turn_speed);
  }
}

void attackTask(void const * argument)
{
  (void)argument;

  /* 上电后先把蜂鸣器关掉，避免一直响 */
  BEEP_OFF();

  for(;;)
  {
    uint8_t escape;

    /* 读取 8 路灰度：白=1、黑=0，正常全 0 */
    follow();

    /* 蜂鸣器跟随测距的"是否找到敌人"实时更新（与下面测试开关无关） */
    beep_update();

    /* 调试用：每轮加一，串口打印可以看到 attack 任务是否在跑 */
    attack_loop_count++;

    /* 铲子动作状态机在 drv_servo.c 的 servo_angle_update() 里：只看正前方那一路（TOF3），
     * 测距有效且距离 <200mm 并连续维持一段时间就抬，保持一会儿自动放下，放下回位后重新累计 */
    servo_angle_update();

    /* 出场应急优先级最高：压白时先转回界内并全速前冲，不做追踪 */
#if (BOUNDARY_DISABLE == 0)
    escape = (boundary_escape() == 0U) ? 0U : 1U;
    attack_spin_ms_left = boundary_spin_ms_left;
    attack_forward_ms_left = boundary_forward_ms_left;
#else
    /* 出界检测已关闭：不读灰度出界状态，attackTask 只做寻敌/停车 */
    escape = 0U;
    attack_spin_ms_left = 0U;
    attack_forward_ms_left = 0U;
#endif
    attack_escape_active = escape;
    if (escape == 0U)
    {
#if (TRACK_DISABLE == 0)
      /* 5 路测距拟合敌人方位并驱动轮子追踪 */
      enemy_track();
#else
      /* 寻敌已关闭：没有压白就停车，只保留灰度出界时的修正动作 */
      servo_speed_set((int8_t)0, (int8_t)0);
#endif
    }

    osDelay(20U);
  }
}
