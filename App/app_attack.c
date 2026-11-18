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

  if (bearing_deg > TRACK_STRAIGHT_BAND_DEG)
  {
    /* 敌人在右侧：左轮正转、右轮反转，原地右转 */
    servo_speed_set((int8_t)TRACK_TURN_SPEED, (int8_t)(-TRACK_TURN_SPEED));
  }
  else if (bearing_deg < -TRACK_STRAIGHT_BAND_DEG)
  {
    /* 敌人在左侧：右轮正转、左轮反转，原地左转 */
    servo_speed_set((int8_t)(-TRACK_TURN_SPEED), (int8_t)TRACK_TURN_SPEED);
  }
  else
  {
    /* 已经对准：两轮同速直行 */
    servo_speed_set((int8_t)TRACK_SPEED, (int8_t)TRACK_SPEED);
  }
}

void attackTask(void const * argument)
{
  (void)argument;

  /* 上电后先把蜂鸣器关掉，避免一直响 */
  BEEP_OFF();

  for(;;)
  {
    /* 读取 8 路灰度（后续循迹 / 防出场用） */
    follow();

    /* 5 路测距拟合敌人方位并驱动轮子追踪 */
    enemy_track();

    osDelay(20U);
  }
}
