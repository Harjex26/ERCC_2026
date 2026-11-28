#include "app_debug.h"
#include "usart.h"
#include "app_guide.h"
#include "app_attack.h"
#include "../Drv/drv_follow.h"
#include "../Drv/drv_servo.h"
#include "stdio.h"
#include <stdarg.h>

uint8_t Usart_dma_buf[2048];

/* 任务句柄定义在 freertos.c；打印出来若为 0 说明该任务创建失败（堆不够） */
extern osThreadId attackHandle;

/* FreeRTOS 堆剩余字节数（heap_4.c） */
extern size_t xPortGetFreeHeapSize(void);

/**
 * @brief 串口DMA发送函数
 * @param huart 串口号 huartx x取1-10
 * @param format 格式化字符串
 * @param ... 参量表
 */
uint8_t usart_printf(UART_HandleTypeDef *huart,const char *format, ...)
{
    va_list args;
    uint32_t length;
    int8_t ret;

    va_start(args, format);
    length = vsnprintf((char *)Usart_dma_buf, 2048, (char *)format, args);
    va_end(args);
    ret=HAL_UART_Transmit_DMA(huart,Usart_dma_buf,length);
    return ret;
}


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
    // if ((has_logged_status == 0U) || (tof200c_app_status != previous_status))
    // {
    //   if (tof200c_app_status == HAL_BUSY)
    //   {
    //     usart_printf(&huart3,"TOF starting\r\n");
    //   }
    //   else if (tof200c_app_status == HAL_OK)
    //   {
    //     usart_printf(&huart3,"TOF init OK: %u sensors\r\n", (unsigned int)TOF200C_SENSOR_COUNT);
    //   }
    //   else
    //   {
    //     usart_printf(&huart3,"TOF unavailable, sensor: %u, stage: %s, API error: %d, HAL I2C error: 0x%08lX\r\n",
    //            (unsigned int)(bsp_tof200c_last_sensor() + 1U),
    //            bsp_tof200c_last_stage(),
    //            (int)bsp_tof200c_last_error(),
    //            (unsigned long)bsp_tof200c_last_hal_error());
    //   }
    //   previous_status = tof200c_app_status;
    //   has_logged_status = 1U;
    // }
    //
    /* 调试：每 20ms 打一行。
     * TOF: 5 路距离（mm）；S: 5 路 RangeStatus（0 才有效）；E: 5 路 enemy_found（1=该路找到敌人）；
     * V: enemy_bearing_valid（1=attack 层找到敌人）；B: 敌人方位角（度）；A: attack 任务循环计数（不涨就是任务没跑）；
     * X: 出场应急标志（1=正在压白出场应急，此时不追踪）；D: guide 任务状态（0=正常）；
     * F: VL53L0X API 错误码；H: HAL I2C 错误位；N: 出错传感器序号+1；
     * K: FreeRTOS 剩余堆字节；T: attack 任务句柄（0=任务创建失败）。
     * 整行先拼好再一次性 DMA 发送：usart_printf 共用一个发送缓冲区，连发多包会互相覆盖。 */
    {
      char line[128];
      int  len = 0;

      len += snprintf(line + len, sizeof(line) - (size_t)len, "TOF:");
      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        len += snprintf(line + len, sizeof(line) - (size_t)len, " %4u",
                        (unsigned int)tof200c_enemy_info[sensor_index].distance_mm);
      }
      len += snprintf(line + len, sizeof(line) - (size_t)len, " S:");
      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        len += snprintf(line + len, sizeof(line) - (size_t)len, "%u",
                        (unsigned int)tof200c_enemy_info[sensor_index].range_status);
      }
      len += snprintf(line + len, sizeof(line) - (size_t)len, " E:");
      for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++)
      {
        len += snprintf(line + len, sizeof(line) - (size_t)len, "%u",
                        (unsigned int)tof200c_enemy_info[sensor_index].enemy_found);
      }
      len += snprintf(line + len, sizeof(line) - (size_t)len, " V:%u B:%d A:%lu X:%u",
                     (unsigned int)enemy_bearing_valid,
                     (int)enemy_bearing_deg,
                     (unsigned long)attack_loop_count,
                     (unsigned int)attack_escape_active);
      /* D: guide 任务状态（0=OK，非 0=正在重试初始化）；F: VL53L0X API 错误码；H: HAL I2C 错误位；N: 出错的传感器序号+1 */
      len += snprintf(line + len, sizeof(line) - (size_t)len, " D:%u F:%d H:%08lX N:%u",
                     (unsigned int)tof200c_app_status,
                     (int)bsp_tof200c_last_error(),
                     (unsigned long)bsp_tof200c_last_hal_error(),
                     (unsigned int)(bsp_tof200c_last_sensor() + 1U));
      (void)snprintf(line + len, sizeof(line) - (size_t)len, " K:%u T:%08lX",
                     (unsigned int)xPortGetFreeHeapSize(),
                     (unsigned long)(uintptr_t)attackHandle);
      (void)snprintf(line + len, sizeof(line) - (size_t)len, "\r\n");
      usart_printf(&huart3, "%s", line);
    }
    /* 出界检测调试行（整行拼好再一次性 DMA 发送，usart_printf 共用缓冲区，连发多包会互相覆盖）：
     *   G : 10 路灰度滤波后的位图，bit0~7=B1~B8（车尾线阵，B1 最右、B8 最左），bit8=F1，bit9=F2，对应位为 1 表示读到白
     *   X : 出界应急是否占用轮子（1=正在旋转/直走，或处理完等待回黑）；SP : 剩余旋转时间 ms；FW : 剩余直走时间 ms
     *   L/R : 左右轮当前生效速度（-100~+100，0=停止）
     *   A : attack 任务循环计数（一直不涨说明 attack 任务没跑） */
    // {
    //   uint16_t gray_mask = 0U;
    //   int8_t   wheel_left = 0;
    //   int8_t   wheel_right = 0;
    //   char     line[128];
    //
    //   gray_mask |= (uint16_t)((B1 != 0U) ? 0x001U : 0U);
    //   gray_mask |= (uint16_t)((B2 != 0U) ? 0x002U : 0U);
    //   gray_mask |= (uint16_t)((B3 != 0U) ? 0x004U : 0U);
    //   gray_mask |= (uint16_t)((B4 != 0U) ? 0x008U : 0U);
    //   gray_mask |= (uint16_t)((B5 != 0U) ? 0x010U : 0U);
    //   gray_mask |= (uint16_t)((B6 != 0U) ? 0x020U : 0U);
    //   gray_mask |= (uint16_t)((B7 != 0U) ? 0x040U : 0U);
    //   gray_mask |= (uint16_t)((B8 != 0U) ? 0x080U : 0U);
    //   gray_mask |= (uint16_t)((F1 != 0U) ? 0x100U : 0U);
    //   gray_mask |= (uint16_t)((F2 != 0U) ? 0x200U : 0U);
    //
    //   servo_get_speed(&wheel_left, &wheel_right);
    //
    //   (void)snprintf(line, sizeof(line),
    //                  "G:%03X X:%u SP:%3u FW:%3u L:%4d R:%4d A:%lu\r\n",
    //                  (unsigned int)gray_mask,
    //                  (unsigned int)attack_escape_active,
    //                  (unsigned int)attack_spin_ms_left,
    //                  (unsigned int)attack_forward_ms_left,
    //                  (int)wheel_left,
    //                  (int)wheel_right,
    //                  (unsigned long)attack_loop_count);
    //   usart_printf(&huart3, "%s", line);
    // }
      /* 10 路灰度 + 寻敌方位角：V=是否找到敌人，B=方位角（-90 最左、0 正前、+90 最右） */
      // usart_printf(&huart3, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d V:%u B:%d\r\n",
      //              B1, B2, B3, B4, B5, B6, B7, B8, F1, F2,
      //              (unsigned int)enemy_bearing_valid, (int)enemy_bearing_deg);
    osDelay(20U);
  }
}
