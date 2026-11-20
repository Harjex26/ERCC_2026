/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "../User/bluetooth.h"
#include "../User/wheel.h"
#include "../User/servo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 超过对应时间（毫秒）没收到有效方向命令，轮子自动回到停止：
 * 前进/后退 200ms，左转/右转 50ms */
#define WHEEL_TIMEOUT_FB_MS    200u
#define WHEEL_TIMEOUT_LR_MS    100u
/* L/R 键：先定长转向的时长（毫秒），与 A/D 的 WHEEL_TIMEOUT_LR_MS 相互独立 */
#define TURN_SEQ_MS            250u
/* L/R 序列相位 */
#define TURN_SEQ_IDLE          0u
#define TURN_SEQ_TURNING       1u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 无法识别的字符统一返回这个值 */
#define WHEEL_CMD_NONE   0xFFu

/* 蓝牙字符 -> 轮子状态；返回 WHEEL_CMD_NONE 表示该字符不处理 */
static uint8_t wheel_cmd_to_state(uint8_t ch)
{
  switch (ch)
  {
  case 'W': return WHEEL_FORWARD;
  case 'S': return WHEEL_BACKWARD;
  case 'A': return WHEEL_LEFT;
  case 'D': return WHEEL_RIGHT;
  case 'O': return WHEEL_STOP;
  default:  return WHEEL_CMD_NONE;
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint8_t  bluetoothData = 0;
  uint8_t  wheelState    = WHEEL_STOP;
  uint8_t  wheelCmd      = 0;
  uint32_t wheelCmdTick  = 0;
  /* L/R 键的"定长转向 -> 升降动作"序列 */
  uint8_t  turnSeqPhase  = TURN_SEQ_IDLE;
  uint8_t  turnSeqState  = WHEEL_STOP;
  uint32_t turnSeqTick   = 0;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  servo_init();
  wheel_init();
  bluetooth_init();
  HAL_TIM_Base_Start_IT(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 轮子：W 前进 / S 后退 / A 左转 / D 右转 / O 停止；
     * 升降舵机：E 抬起/放下切换一次；F 抬起 -> 保持一段时间 -> 自动放下；
     * K：连续升降开/关；
     * L / R：先按 TURN_SEQ_MS 定长左/右转，转完再执行和 F 一样的升降动作；
     * 其它字符一律丢弃。 */
    while ((bluetoothData = bluetooth_rx()) != 0u)
    {
      /* E / F / K 只动升降舵机，不改变轮子状态，也不刷新轮子的超时计时 */
      if (bluetoothData == 'E')
      {
        servo_toggle();
        continue;
      }
      if (bluetoothData == 'F')
      {
        servo_lift_cycle_start();
        continue;
      }
      if (bluetoothData == 'K')
      {
        servo_k_toggle();
        continue;
      }

      /* L / R：先定长转向，转完再执行 F 键的升降动作 */
      if (bluetoothData == 'L' || bluetoothData == 'R')
      {
        if (turnSeqPhase == TURN_SEQ_IDLE)   /* 序列进行中重复按忽略 */
        {
          turnSeqState = (bluetoothData == 'L') ? WHEEL_LEFT : WHEEL_RIGHT;
          wheel(turnSeqState);
          wheelState   = turnSeqState;
          turnSeqTick  = HAL_GetTick();
          wheelCmdTick = turnSeqTick;
          turnSeqPhase = TURN_SEQ_TURNING;
        }
        continue;
      }

      /* 定长转向进行中：忽略 W/S/A/D/O，避免和转向序列抢轮子 */
      if (turnSeqPhase != TURN_SEQ_IDLE)
      {
        continue;
      }

      wheelCmd = wheel_cmd_to_state(bluetoothData);
      if (wheelCmd != WHEEL_CMD_NONE)
      {
        if (wheelCmd != wheelState)
        {
          wheelState = wheelCmd;
          wheel(wheelState);
        }
        wheelCmdTick = HAL_GetTick();
      }
    }

    /* L/R 键：定长转向结束后停车，并执行与 F 键相同的升降动作 */
    if (turnSeqPhase == TURN_SEQ_TURNING &&
        (HAL_GetTick() - turnSeqTick) >= TURN_SEQ_MS)
    {
      wheel(WHEEL_STOP);
      wheelState   = WHEEL_STOP;
      turnSeqPhase = TURN_SEQ_IDLE;
      servo_lift_cycle_start();
    }

    /* 推进 F / K 键的定时流程 */
    servo_poll();

    /* 超过对应时间没收到新的有效命令，自动回停止（引脚常低）：
     * 前进/后退 200ms，左转/右转 50ms */
    if (turnSeqPhase == TURN_SEQ_IDLE && wheelState != WHEEL_STOP)
    {
      const uint32_t timeout = (wheelState == WHEEL_FORWARD ||
                                wheelState == WHEEL_BACKWARD)
                                   ? WHEEL_TIMEOUT_FB_MS
                                   : WHEEL_TIMEOUT_LR_MS;
      if ((HAL_GetTick() - wheelCmdTick) >= timeout)
      {
        wheel(WHEEL_STOP);
        wheelState = WHEEL_STOP;
      }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
