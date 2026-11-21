#include "drv_follow.h"

uint8_t B1,B2,B3,B4,B5,B6,B7,B8,F1,F2;

// °×:1  ºÚ:0
// 8P ºÚ-ÃðµÆ  °×-ÁÁµÆ  Ð£×¼£º³¤°´ÖÁ¿ìÉÁ£¬ÏÈºÚ¶Ì°´£¬ÔÙ°×¶Ì°´\
// 1P ºÚ-ÃðµÆ  °×-ÁÁµÆ
void follow(void){
	if(HAL_GPIO_ReadPin(B1_GPIO_Port,B1_Pin) == GPIO_PIN_SET){
		B1 = 1;
	}else B1 = 0;
	
	if(HAL_GPIO_ReadPin(B2_GPIO_Port,B2_Pin) == GPIO_PIN_SET){
		B2 = 1;
	}else B2 = 0;
	
	if(HAL_GPIO_ReadPin(B3_GPIO_Port,B3_Pin) == GPIO_PIN_SET){
		B3 = 1;
	}else B3 = 0;
	
	if(HAL_GPIO_ReadPin(B4_GPIO_Port,B4_Pin) == GPIO_PIN_SET){
		B4 = 1;
	}else B4 = 0;
	
	if(HAL_GPIO_ReadPin(B5_GPIO_Port,B5_Pin) == GPIO_PIN_SET){
		B5 = 1;
	}else B5 = 0;
	
	if(HAL_GPIO_ReadPin(B6_GPIO_Port,B6_Pin) == GPIO_PIN_SET){
		B6 = 1;
	}else B6 = 0;
	
	if(HAL_GPIO_ReadPin(B7_GPIO_Port,B7_Pin) == GPIO_PIN_SET){
		B7 = 1;
	}else B7 = 0;
	
	if(HAL_GPIO_ReadPin(B8_GPIO_Port,B8_Pin) == GPIO_PIN_SET){
		B8 = 1;
	}else B8 = 0;
	
	if(HAL_GPIO_ReadPin(F1_GPIO_Port,F1_Pin) == GPIO_PIN_SET){
		F1 = 0;
	}else F1 = 1;
	
	if(HAL_GPIO_ReadPin(F2_GPIO_Port,F2_Pin) == GPIO_PIN_SET){
		F2 = 0;
	}else F2 = 1;
}

