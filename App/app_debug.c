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
				printf("TOF init OK\r\n");
			}
			else
			{
				printf("TOF unavailable, stage: %s, API error: %d, HAL I2C error: 0x%08lX\r\n",
				       bsp_tof200c_last_stage(),
				       (int)bsp_tof200c_last_error(),
				       (unsigned long)bsp_tof200c_last_hal_error());
			}
			previous_status = tof200c_app_status;
			has_logged_status = 1U;
		}

		if (tof200c_app_status == HAL_OK)
		{
			printf("%u,%u\r\n",
			       (unsigned int)tof200c_distance_mm,
			       (unsigned int)tof200c_range_status);
		}

		osDelay(100U);
  }
  /* USER CODE END debugTask */
}
