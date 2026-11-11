#include "main.h"
#include "tim.h"
#include "drv_servo.h"

/* 目标脉宽（单位：tick，1 tick = 10us），中断里使用 */
static volatile uint16_t servo_pulse_left = SERVO_NEUTRAL_TICKS;
static volatile uint16_t servo_pulse_right = SERVO_NEUTRAL_TICKS;

/* 当前 20ms 周期内的 tick 计数 */
static volatile uint16_t servo_tick_count = 0u;

/* 当前引脚电平，只在需要翻转时才写 GPIO，减少中断里的开销 */
static uint8_t servo_level_left = 0u;
static uint8_t servo_level_right = 0u;

/*
 * 左轮：速度为正时逆时针转（脉宽 1.5ms -> 1.7ms），为负时顺时针转（1.5ms -> 1.3ms）
 */
static uint16_t servo_speed_to_pulse_left(int8_t speed)
{
  int16_t pulse = (int16_t)SERVO_NEUTRAL_TICKS
                + ((int16_t)speed * (int16_t)SERVO_FULL_OFFSET_TICKS) / 100;

  return (uint16_t)pulse;
}

/*
 * 右轮：与左轮对装，镜像处理；速度为正时顺时针转（脉宽 1.5ms -> 1.3ms）
 */
static uint16_t servo_speed_to_pulse_right(int8_t speed)
{
  int16_t pulse = (int16_t)SERVO_NEUTRAL_TICKS
                - ((int16_t)speed * (int16_t)SERVO_FULL_OFFSET_TICKS) / 100;

  return (uint16_t)pulse;
}

/* 初始化：两路输出低电平、目标脉宽置中位，并启动 TIM2 更新中断 */
void servo_init(void)
{
  servo_tick_count = 0u;
  servo_pulse_left = SERVO_NEUTRAL_TICKS;
  servo_pulse_right = SERVO_NEUTRAL_TICKS;
  servo_level_left = 0u;
  servo_level_right = 0u;

  HAL_GPIO_WritePin(Wheel_L_GPIO_Port, Wheel_L_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Wheel_R_GPIO_Port, Wheel_R_Pin, GPIO_PIN_RESET);

  HAL_TIM_Base_Start_IT(&htim2);
}

/*
 * 设置左右轮速度
 * @param speed_left  左轮速度，-100（全速后退）~ +100（全速前进）
 * @param speed_right 右轮速度，-100（全速后退）~ +100（全速前进）
 */
void servo_speed_set(int8_t speed_left, int8_t speed_right)
{
  if (speed_left > 100)
  {
    speed_left = 100;
  }
  else if (speed_left < -100)
  {
    speed_left = -100;
  }

  if (speed_right > 100)
  {
    speed_right = 100;
  }
  else if (speed_right < -100)
  {
    speed_right = -100;
  }

  servo_pulse_left = servo_speed_to_pulse_left(speed_left);
  servo_pulse_right = servo_speed_to_pulse_right(speed_right);
}

/*
 * TIM2 更新中断（每 10us 一次）里调用
 * 一个 20ms 周期 = 2000 tick，各路在自己脉宽内保持高电平，其余时间保持低电平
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
