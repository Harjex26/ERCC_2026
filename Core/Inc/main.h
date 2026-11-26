/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "cmsis_os.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B3_Pin GPIO_PIN_2
#define B3_GPIO_Port GPIOE
#define B4_Pin GPIO_PIN_3
#define B4_GPIO_Port GPIOE
#define B5_Pin GPIO_PIN_4
#define B5_GPIO_Port GPIOE
#define B6_Pin GPIO_PIN_5
#define B6_GPIO_Port GPIOE
#define B7_Pin GPIO_PIN_6
#define B7_GPIO_Port GPIOE
#define XSHUT1_Pin GPIO_PIN_0
#define XSHUT1_GPIO_Port GPIOA
#define XSHUT2_Pin GPIO_PIN_1
#define XSHUT2_GPIO_Port GPIOA
#define XSHUT3_Pin GPIO_PIN_2
#define XSHUT3_GPIO_Port GPIOA
#define XSHUT4_Pin GPIO_PIN_3
#define XSHUT4_GPIO_Port GPIOA
#define XSHUT5_Pin GPIO_PIN_4
#define XSHUT5_GPIO_Port GPIOA
#define BEEP_Pin GPIO_PIN_1
#define BEEP_GPIO_Port GPIOB
#define B8_Pin GPIO_PIN_7
#define B8_GPIO_Port GPIOE
#define F1_Pin GPIO_PIN_8
#define F1_GPIO_Port GPIOE
#define F2_Pin GPIO_PIN_9
#define F2_GPIO_Port GPIOE
#define Wheel_L_Pin GPIO_PIN_11
#define Wheel_L_GPIO_Port GPIOE
#define Wheel_R_Pin GPIO_PIN_13
#define Wheel_R_GPIO_Port GPIOE
#define LED_Pin GPIO_PIN_7
#define LED_GPIO_Port GPIOD
#define B1_Pin GPIO_PIN_0
#define B1_GPIO_Port GPIOE
#define B2_Pin GPIO_PIN_1
#define B2_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
