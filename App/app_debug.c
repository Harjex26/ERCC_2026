#include "app_debug.h"
#include "usart.h"
#include "app_guide.h"
#include "app_attack.h"
#include "../Drv/drv_follow.h"

/* 串口调试（逻辑与 ERCC 参考工程一致）：
 *   1) 测距状态变化时打印一行诊断，初始化失败会给出是第几片、卡在哪一步、API/HAL 错误码；
 *   2) 状态正常时每 20ms 打印一轮各路距离。
 */
void debugTask(void const * argument)
{
  uint8_t sensor_index;
  HAL_StatusTypeDef previous_status = HAL_ERROR;
  uint8_t has_logged_status = 0U;

  (void)argument;

  for(;;)
  {
//    if ((has_logged_status == 0U) || (tof200c_app_status != previous_status))
//    {
//      if (tof200c_app_status == HAL_BUSY)
//      {
//        printf("TOF starting\r\n");
//      }
//      else if (tof200c_app_status == HAL_OK)
//      {
//        printf("TOF init OK: %u sensors\r\n", (unsigned int)TOF200C_SENSOR_COUNT);
//      }
//      else
//      {
//        printf("TOF unavailable, sensor: %u, stage: %s, API error: %d, HAL I2C error: 0x%08lX\r\n",
//               (unsigned int)(bsp_tof200c_last_sensor() + 1U),
//               bsp_tof200c_last_stage(),
//               (int)bsp_tof200c_last_error(),
//               (unsigned long)bsp_tof200c_last_hal_error());
//      }
//      previous_status = tof200c_app_status;
//      has_logged_status = 1U;
//    }

//    if (tof200c_app_status == HAL_OK)
//    {
//      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
//      {
//        printf("TOF%u:%4u", (unsigned int)(sensor_index + 1U),
//               (unsigned int)tof200c_enemy_info[sensor_index].distance_mm);
//      }
//      printf("\r\n");
//    }
//		printf("%u,%u,%u,%u,%u,%u,%u,%u\r\n",B1,B2,B3,B4,B5,B6,B7,B8);
		printf("%u,%u\r\n",F1,F2);

    osDelay(20U);
  }
}
