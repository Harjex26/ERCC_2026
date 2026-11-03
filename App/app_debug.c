#include "app_debug.h"
#include "usart.h"
#include "app_guide.h"
#include "bsp_tof200c.h"

void debugTask(void const * argument)
{
  /* USER CODE BEGIN debugTask */
	HAL_StatusTypeDef previous_status = HAL_ERROR;
	uint8_t has_logged_status = 0U;

	(void)argument;
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  for(;;)
  {
		if (has_logged_status == 0U || tof200c_app_status != previous_status)
		{
			if (tof200c_app_status == HAL_BUSY)
			{
				printf("TOF starting\r\n");
			}
			else if (tof200c_app_status == HAL_OK)
			{
				printf("TOF init OK: %u sensors\r\n", (unsigned int)TOF200C_SENSOR_COUNT);
			}
			else
			{
				printf("TOF unavailable, sensor: %u, stage: %s, API error: %d, HAL I2C error: 0x%08lX\r\n",
				       (unsigned int)(bsp_tof200c_last_sensor() + 1U),
				       bsp_tof200c_last_stage(),
				       (int)bsp_tof200c_last_error(),
				       (unsigned long)bsp_tof200c_last_hal_error());
			}
			previous_status = tof200c_app_status;
			has_logged_status = 1U;
		}

		if (tof200c_app_status == HAL_OK)
		{
			printf("TOF1: %u,%u | TOF2: %u,%u | TOF3: %u,%u | TOF4: %u,%u | TOF5: %u,%u\r\n",
			       (unsigned int)tof200c_distance_mm[0],
			       (unsigned int)tof200c_range_status[0],
			       (unsigned int)tof200c_distance_mm[1],
			       (unsigned int)tof200c_range_status[1],
			       (unsigned int)tof200c_distance_mm[2],
			       (unsigned int)tof200c_range_status[2],
			       (unsigned int)tof200c_distance_mm[3],
			       (unsigned int)tof200c_range_status[3],
			       (unsigned int)tof200c_distance_mm[4],
			       (unsigned int)tof200c_range_status[4]);
		}

		osDelay(100U);
  }
  /* USER CODE END debugTask */
}
