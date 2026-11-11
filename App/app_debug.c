#include "app_debug.h"
#include "usart.h"
#include "app_guide.h"
#include "../Drv/drv_follow.h"

void debugTask(void const * argument)
{
	(void)argument;
  for(;;)
  {
//		printf("TOF1: %u,%u | TOF2: %u,%u | TOF3: %u,%u | TOF4: %u,%u | TOF5: %u,%u\r\n",
//		       (unsigned int)tof200c_distance_mm[0],
//		       (unsigned int)tof200c_range_status[0],
//		       (unsigned int)tof200c_distance_mm[1],
//		       (unsigned int)tof200c_range_status[1],
//		       (unsigned int)tof200c_distance_mm[2],
//		       (unsigned int)tof200c_range_status[2],
//		       (unsigned int)tof200c_distance_mm[3],
//		       (unsigned int)tof200c_range_status[3],
//		       (unsigned int)tof200c_distance_mm[4],
//		       (unsigned int)tof200c_range_status[4]);

		printf("%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n",B1,B2,B3,B4,B5,B6,B7,B8,F1,F2);
		
		osDelay(20U); 
  }
}
