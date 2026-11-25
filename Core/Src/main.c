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
/* F 键：铲之前先前进 / 铲之后继续前进的时长（毫秒），L/R 序列共用 */
#define F_PRE_DRIVE_MS         200u
#define F_POST_DRIVE_MS        200u
/* L/R 键：先定长转向的时长（毫秒），与 A/D 的 WHEEL_TIMEOUT_LR_MS 相互独立 */
#define TURN_SEQ_MS            250u
/* 自动序列相位：F 键 = 铲抬起时先放下 -> 前进 -> 停车铲一次 -> 前进；
 * L/R = 定长转向 -> 上述前进/铲流程 */
#define AUTO_SEQ_IDLE          0u
#define AUTO_SEQ_TURNING       1u
#define AUTO_SEQ_FORWARD_A     2u
#define AUTO_SEQ_SCOOP         3u
#define AUTO_SEQ_FORWARD_B     4u
#define AUTO_SEQ_PRE_DOWN      5u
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

/* 自动序列（F / L/R）进行中收到 O / E / K：立即停车并中止序列 */
static void auto_seq_abort(uint8_t *phase, uint8_t *state)
{
  if (*phase != AUTO_SEQ_IDLE)
  {
    wheel(WHEEL_STOP);
    *state = WHEEL_STOP;
    *phase = AUTO_SEQ_IDLE;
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
  /* 自动序列：L/R 定长转向 -> 前进，以及 F 键的前进 + 铲一次 */
  uint8_t  autoSeqPhase  = AUTO_SEQ_IDLE;
  uint32_t autoSeqTick   = 0;
  uint8_t  turnDir       = WHEEL_STOP;   /* L/R 序列的转向方向 */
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
     * 铲：E 抬起/放下切换一次；K 连续升降开/关；
     * F：铲抬起时先放下；前进 F_PRE_DRIVE_MS -> 停车铲抬起/放下一次 -> 再前进 F_POST_DRIVE_MS；
     * L / R：先按 TURN_SEQ_MS 定长左/右转，转完再执行和 F 相同的流程；
     * 铲的动作不可打断：动作进行中按下的 E / F / K 先排队，等这段转动停住再执行；
     * 自动序列进行中忽略 W/S/A/D/F/L/R，按 O 立即停车中止，按 E/K 先停车再把铲交给手动；
     * 其它字符一律丢弃。 */
    while ((bluetoothData = bluetooth_rx()) != 0u)
    {
      /* 自动序列进行中按 O：停车中止；按 E / K：先停车中止，再由下面的分支手动控制铲 */
      if (autoSeqPhase != AUTO_SEQ_IDLE &&
          (bluetoothData == 'O' || bluetoothData == 'E' || bluetoothData == 'K'))
      {
        auto_seq_abort(&autoSeqPhase, &wheelState);
        if (bluetoothData == 'O')
        {
          continue;
        }
      }

      /* E / F / K 只动铲/舵机，不刷新轮子的超时计时 */
      if (bluetoothData == 'E')
      {
        servo_toggle();
        continue;
      }
      if (bluetoothData == 'F')
      {
        if (autoSeqPhase == AUTO_SEQ_IDLE)   /* 序列进行中重复按忽略 */
        {
          autoSeqTick  = HAL_GetTick();
          wheelCmdTick = autoSeqTick;
          if (servo_lift_is_up())
          {
            /* 铲是抬起的：先放下并等它到位，再走第一段前进 */
            servo_lift_down();
            autoSeqPhase = AUTO_SEQ_PRE_DOWN;
          }
          else
          {
            wheelState   = WHEEL_FORWARD;
            wheel(wheelState);
            autoSeqPhase = AUTO_SEQ_FORWARD_A;
          }
        }
        continue;
      }
      if (bluetoothData == 'K')
      {
        servo_k_toggle();
        continue;
      }

      /* L / R：先定长转向，转完再前进并铲一次（和 F 相同） */
      if (bluetoothData == 'L' || bluetoothData == 'R')
      {
        if (autoSeqPhase == AUTO_SEQ_IDLE)   /* 序列进行中重复按忽略 */
        {
          turnDir      = (bluetoothData == 'L') ? WHEEL_LEFT : WHEEL_RIGHT;
          wheelState   = turnDir;
          wheel(turnDir);
          wheelCmdTick = HAL_GetTick();
          autoSeqTick  = wheelCmdTick;
          autoSeqPhase = AUTO_SEQ_TURNING;
        }
        continue;
      }

      /* 自动序列进行中：忽略 W/S/A/D，避免和序列抢轮子 */
      if (autoSeqPhase != AUTO_SEQ_IDLE)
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

    /* 自动序列：先走一段 -> 停车铲一次 -> 再走一段。
     * 铲的"抬起 -> 保持 -> 放下"由 servo_poll() 自己走完，这里只等它结束 */
    {
      const uint32_t now = HAL_GetTick();

      if (autoSeqPhase == AUTO_SEQ_PRE_DOWN && !servo_lift_is_up())
      {
        /* 铲真的落到底了（转动过程也算在内）：开始第一段前进 */
        wheelState   = WHEEL_FORWARD;
        wheel(wheelState);
        autoSeqTick  = now;
        autoSeqPhase = AUTO_SEQ_FORWARD_A;
      }
      else if (autoSeqPhase == AUTO_SEQ_TURNING && (now - autoSeqTick) >= TURN_SEQ_MS)
      {
        /* L/R 转向结束：进入和 F 相同的第一段前进 */
        wheelState   = WHEEL_FORWARD;
        wheel(wheelState);
        autoSeqTick  = now;
        autoSeqPhase = AUTO_SEQ_FORWARD_A;
      }
      else if (autoSeqPhase == AUTO_SEQ_FORWARD_A &&
               (now - autoSeqTick) >= F_PRE_DRIVE_MS)
      {
        /* 第一段走完：停车，开始铲 */
        wheel(WHEEL_STOP);
        wheelState   = WHEEL_STOP;
        servo_lift_cycle_start();
        autoSeqTick  = now;
        autoSeqPhase = AUTO_SEQ_SCOOP;
      }
      else if (autoSeqPhase == AUTO_SEQ_SCOOP && !servo_lift_cycle_busy())
      {
        /* 铲放下到位：再走第二段 */
        wheelState   = WHEEL_FORWARD;
        wheel(wheelState);
        autoSeqTick  = now;
        autoSeqPhase = AUTO_SEQ_FORWARD_B;
      }
      else if (autoSeqPhase == AUTO_SEQ_FORWARD_B &&
               (now - autoSeqTick) >= F_POST_DRIVE_MS)
      {
        wheel(WHEEL_STOP);
        wheelState   = WHEEL_STOP;
        autoSeqPhase = AUTO_SEQ_IDLE;
      }
    }

    /* 推进 F / K 键的定时流程 */
    servo_poll();

    /* 超过对应时间没收到新的有效命令，自动回停止（引脚常低）：
     * 前进/后退 200ms，左转/右转 50ms */
    if (autoSeqPhase == AUTO_SEQ_IDLE && wheelState != WHEEL_STOP)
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
