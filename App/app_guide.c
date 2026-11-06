#include "app_guide.h"

#define TOF200C_SAMPLE_PERIOD_MS 50U
#define TOF200C_RETRY_PERIOD_MS  1000U

volatile uint16_t tof200c_distance_mm[TOF200C_SENSOR_COUNT];
volatile uint8_t tof200c_range_status[TOF200C_SENSOR_COUNT];

void guideTask(void const * argument)
{
  uint8_t sensor_index;

  (void)argument;

  for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
  {
    tof200c_distance_mm[sensor_index] = 0U;
    tof200c_range_status[sensor_index] = 0U;
  }

  for (;;)
  {
    if (bsp_tof200c_init() != HAL_OK ||
        bsp_tof200c_set_mode(TOF200C_MODE_DEFAULT) != HAL_OK)
    {
      osDelay(TOF200C_RETRY_PERIOD_MS);
      continue;
    }

    for (;;)
    {
      uint8_t measurement_failed = 0U;

      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        uint16_t distance_mm;
        uint8_t range_status;

        if (bsp_tof200c_measure(sensor_index, &distance_mm, &range_status) != HAL_OK)
        {
          measurement_failed = 1U;
          break;
        }

        tof200c_distance_mm[sensor_index] = distance_mm;
        tof200c_range_status[sensor_index] = range_status;
      }

      if (measurement_failed != 0U)
      {
        break;
      }

      osDelay(TOF200C_SAMPLE_PERIOD_MS);
    }

    osDelay(TOF200C_RETRY_PERIOD_MS);
  }
}
