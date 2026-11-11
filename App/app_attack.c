#include "app_attack.h"
#include "../Drv/drv_follow.h"
#include "../Drv/drv_servo.h"

void attackTask(void const * argument)
{
  /* USER CODE BEGIN attackTask */
  /* Infinite loop */
  for(;;)
  {
		follow();
		servo_speed_set(100,100);
    osDelay(1);
  }
  /* USER CODE END attackTask */
}

