#include "app_guide.h"

/* 一轮 5 路都量完之后的等待时间（逻辑与 ERCC 参考工程一致） */
#define TOF200C_SAMPLE_PERIOD_MS 50U
#define TOF200C_RETRY_PERIOD_MS  1000U

volatile tof200c_enemy_info_t tof200c_enemy_info[TOF200C_SENSOR_COUNT];
volatile HAL_StatusTypeDef tof200c_sensor_status[TOF200C_SENSOR_COUNT];
volatile HAL_StatusTypeDef tof200c_app_status = HAL_BUSY;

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
      /* 某一片没应答 / 地址分配失败：整轮失败，点亮 LED 后重来 */
      tof200c_app_status = HAL_ERROR;
      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        tof200c_sensor_status[sensor_index] = HAL_ERROR;
      }
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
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
        uint8_t range_status;

        if (bsp_tof200c_measure(sensor_index, &distance_mm, &range_status) != HAL_OK)
        {
          tof200c_sensor_status[sensor_index] = HAL_ERROR;
          cycle_status = HAL_ERROR;
          break;
        }

        /* 每量完一路就发布（与 ERCC 参考工程一致） */
        tof200c_enemy_info[sensor_index].distance_mm = distance_mm;
        tof200c_enemy_info[sensor_index].range_status = range_status;
        if ((range_status == 0U) &&
            (distance_mm >= TOF200C_ENEMY_MIN_DISTANCE_MM) &&
            (distance_mm <= TOF200C_ENEMY_MAX_DISTANCE_MM))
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
        /* 某一路测量失败（I2C 掉线 / 地址丢失）：点亮 LED，回外层重新初始化 */
        tof200c_app_status = HAL_ERROR;
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
        break;
      }

      tof200c_app_status = HAL_OK;
      osDelay(TOF200C_SAMPLE_PERIOD_MS);
    }

    osDelay(TOF200C_RETRY_PERIOD_MS);
  }
}
