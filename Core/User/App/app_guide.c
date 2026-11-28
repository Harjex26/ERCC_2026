#include "app_guide.h"

/* 一轮 5 路都量完之后的等待时间（逻辑与 ERCC 参考工程一致） */
#define TOF200C_SAMPLE_PERIOD_MS 50U
#define TOF200C_RETRY_PERIOD_MS  1000U

volatile tof200c_enemy_info_t tof200c_enemy_info[TOF200C_SENSOR_COUNT];
volatile HAL_StatusTypeDef tof200c_sensor_status[TOF200C_SENSOR_COUNT];
volatile HAL_StatusTypeDef tof200c_app_status = HAL_BUSY;

/* 每路上一拍的滤波结果；filtered_valid=0 表示还没收到过有效读数 */
static uint16_t tof_filtered_distance[TOF200C_SENSOR_COUNT];
static uint8_t  tof_filtered_valid[TOF200C_SENSOR_COUNT];

/*
 * 一阶低通（指数滑动平均）：filtered += (raw - filtered) / 2^TOF200C_LPF_SHIFT
 * 只在 RangeStatus==0 时调用；首次有效读数、或与当前滤波值相差超过
 * TOF200C_LPF_RESET_MM（目标突然出现/消失）时直接重置成原始值，避免严重滞后。
 * @param sensor_index 传感器序号 0~TOF200C_SENSOR_COUNT-1
 * @param raw_mm 本次有效原始距离（mm）
 * @retval 滤波后的距离（mm）
 */
static uint16_t tof200c_filter_update(uint8_t sensor_index, uint16_t raw_mm)
{
  int32_t delta;
  uint16_t filtered = tof_filtered_distance[sensor_index];

  if (tof_filtered_valid[sensor_index] == 0U)
  {
    tof_filtered_distance[sensor_index] = raw_mm;
    tof_filtered_valid[sensor_index] = 1U;
    return raw_mm;
  }

  delta = (int32_t)raw_mm - (int32_t)filtered;
  if (((delta < 0) ? -delta : delta) > (int32_t)TOF200C_LPF_RESET_MM)
  {
    tof_filtered_distance[sensor_index] = raw_mm;
    return raw_mm;
  }

  filtered = (uint16_t)((int32_t)filtered + (delta / (int32_t)(1UL << TOF200C_LPF_SHIFT)));
  tof_filtered_distance[sensor_index] = filtered;
  return filtered;
}

void guideTask(void const * argument)
{
  uint8_t sensor_index;

  (void)argument;

  for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
  {
    tof200c_enemy_info[sensor_index].distance_mm = 0U;
    tof200c_enemy_info[sensor_index].range_status = 0U;
    tof200c_enemy_info[sensor_index].enemy_found = 0U;
    tof200c_sensor_status[sensor_index] = HAL_BUSY;
    tof_filtered_distance[sensor_index] = 0U;
    tof_filtered_valid[sensor_index] = 0U;
  }

  /* LED 默认熄灭；有测距模块离线时点亮 */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  for (;;)
  {
    tof200c_app_status = HAL_BUSY;
    for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
    {
      tof200c_sensor_status[sensor_index] = HAL_BUSY;
    }

    if (bsp_tof200c_init() != HAL_OK ||
        bsp_tof200c_set_mode(TOF200C_MODE_DEFAULT) != HAL_OK)
    {
      /* 某一片没应答 / 地址分配失败：整轮失败，点亮 LED 后重来。
       * 先复位一次 I2C 总线：从机被打断时可能一直拉低 SDA，光重试是永远好不了的。 */
      tof200c_app_status = HAL_ERROR;
      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        tof200c_sensor_status[sensor_index] = HAL_ERROR;
      }
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
      bsp_tof200c_bus_recover();
      osDelay(TOF200C_RETRY_PERIOD_MS);
      continue;
    }

    for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
    {
      tof200c_sensor_status[sensor_index] = HAL_OK;
    }
    /* 全部在线：LED 熄灭 */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

    for (;;)
    {
      HAL_StatusTypeDef cycle_status = HAL_OK;

      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        uint16_t distance_mm;
        uint16_t filtered_mm;
        uint8_t range_status;

        if (bsp_tof200c_measure(sensor_index, &distance_mm, &range_status) != HAL_OK)
        {
          tof200c_sensor_status[sensor_index] = HAL_ERROR;
          cycle_status = HAL_ERROR;
          break;
        }

        /* 有效读数做一阶低通；无效读数（无目标/相位失败）不参与滤波 */
        if (range_status == 0U)
        {
          filtered_mm = tof200c_filter_update(sensor_index, distance_mm);
        }
        else
        {
          filtered_mm = distance_mm;
        }

        /* 每量完一路就发布（与 ERCC 参考工程一致） */
        tof200c_enemy_info[sensor_index].distance_mm = filtered_mm;
        tof200c_enemy_info[sensor_index].range_status = range_status;
        if ((range_status == 0U) &&
            (filtered_mm >= TOF200C_ENEMY_MIN_DISTANCE_MM) &&
            (filtered_mm <= TOF200C_ENEMY_MAX_DISTANCE_MM))
        {
          tof200c_enemy_info[sensor_index].enemy_found = 1U;
        }
        else
        {
          tof200c_enemy_info[sensor_index].enemy_found = 0U;
        }
        tof200c_sensor_status[sensor_index] = HAL_OK;
      }

      if (cycle_status != HAL_OK)
      {
        /* 某一路测量失败（I2C 掉线 / 地址丢失）：点亮 LED，复位总线后回外层重新初始化 */
        tof200c_app_status = HAL_ERROR;
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
        bsp_tof200c_bus_recover();
        break;
      }

      tof200c_app_status = HAL_OK;
      osDelay(TOF200C_SAMPLE_PERIOD_MS);
    }

    osDelay(TOF200C_RETRY_PERIOD_MS);
  }
}
