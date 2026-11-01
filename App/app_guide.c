#include "app_guide.h"
#include "../Drv/drv_servo.h"
#include "bsp_tof200c.h"

#define TOF200C_SAMPLE_PERIOD_MS 50U
#define TOF200C_RETRY_PERIOD_MS  1000U

volatile uint16_t tof200c_distance_mm;
volatile uint8_t tof200c_range_status;
volatile HAL_StatusTypeDef tof200c_app_status = HAL_BUSY;

void guideTask(void const * argument)
{
  (void)argument;

  for (;;)
  {
    if (bsp_tof200c_init() != HAL_OK ||
        bsp_tof200c_set_mode(TOF200C_MODE_DEFAULT) != HAL_OK)
    {
      tof200c_app_status = HAL_ERROR;
      osDelay(TOF200C_RETRY_PERIOD_MS);
      continue;
    }

    for (;;)
    {
      uint16_t distance_mm;
      uint8_t range_status;

      if (bsp_tof200c_measure(&distance_mm, &range_status) != HAL_OK)
      {
        tof200c_app_status = HAL_ERROR;
        break;
      }

      tof200c_distance_mm = distance_mm;
      tof200c_range_status = range_status;
      tof200c_app_status = HAL_OK;
      osDelay(TOF200C_SAMPLE_PERIOD_MS);
    }

    osDelay(TOF200C_RETRY_PERIOD_MS);
  }
}
