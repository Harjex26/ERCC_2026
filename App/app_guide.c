#include "app_guide.h"
#include "../Drv/drv_servo.h"

#define TOF200C_SAMPLE_PERIOD_MS 50U
#define TOF200C_RETRY_PERIOD_MS  1000U

volatile uint16_t tof200c_distance_mm[TOF200C_SENSOR_COUNT];
volatile uint8_t tof200c_range_status[TOF200C_SENSOR_COUNT];
volatile HAL_StatusTypeDef tof200c_sensor_status[TOF200C_SENSOR_COUNT];
volatile HAL_StatusTypeDef tof200c_app_status = HAL_BUSY;

void guideTask(void const * argument)
{
  uint8_t sensor_index;

  (void)argument;

  for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
  {
    tof200c_distance_mm[sensor_index] = 0U;
    tof200c_range_status[sensor_index] = 0U;
    tof200c_sensor_status[sensor_index] = HAL_BUSY;
  }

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
      tof200c_app_status = HAL_ERROR;
      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        tof200c_sensor_status[sensor_index] = HAL_ERROR;
      }
      osDelay(TOF200C_RETRY_PERIOD_MS);
      continue;
    }

    for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
    {
      tof200c_sensor_status[sensor_index] = HAL_OK;
    }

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

        tof200c_distance_mm[sensor_index] = distance_mm;
        tof200c_range_status[sensor_index] = range_status;
        tof200c_sensor_status[sensor_index] = HAL_OK;
      }

      if (cycle_status != HAL_OK)
      {
        tof200c_app_status = HAL_ERROR;
        break;
      }

      tof200c_app_status = HAL_OK;
      osDelay(TOF200C_SAMPLE_PERIOD_MS);
    }

    osDelay(TOF200C_RETRY_PERIOD_MS);
  }
}
