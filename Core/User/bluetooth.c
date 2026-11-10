//
// Created by LEGION on 2026/11/10.
//

#include "bluetooth.h"

/*
 * DMA 逐字节接收，每收到 1 字节就在完成回调里入队，然后立刻挂下一次接收。
 * 主循环从队列里取字节，这样连续多个字节（例如串口助手带\r\n）一个都不会丢，
 * 也不会像"每次轮询才挂一次DMA"那样读到重复的旧字节。
 */
#define BT_FIFO_SIZE  16u
#define BT_FIFO_MASK  (BT_FIFO_SIZE - 1u)

static uint8_t s_rx_byte;                 /* DMA 目标 */
static uint8_t s_fifo[BT_FIFO_SIZE];
static volatile uint8_t s_head = 0u;      /* 写指针（中断里改） */
static volatile uint8_t s_tail = 0u;      /* 读指针（主循环改） */

/* 上电初始化时调用一次，启动连续接收 */
void bluetooth_init(void)
{
    s_head = 0u;
    s_tail = 0u;
    HAL_UART_Receive_DMA(&huart1, &s_rx_byte, 1u);
}

/* DMA 接收完成回调：每个字节都进队列，再挂下一次接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint8_t next = (uint8_t)((s_head + 1u) & BT_FIFO_MASK);
        if (next != s_tail)               /* 队列未满才存，满了丢掉这一个字节 */
        {
            s_fifo[s_head] = s_rx_byte;
            s_head = next;
        }
        HAL_UART_Receive_DMA(huart, &s_rx_byte, 1u);
    }
}

/* 取一个已收到的字节，没有新数据时返回 0 */
uint8_t bluetooth_rx(void)
{
    uint8_t ch;

    if (s_tail == s_head)
    {
        return 0u;
    }
    ch = s_fifo[s_tail];
    s_tail = (uint8_t)((s_tail + 1u) & BT_FIFO_MASK);
    return ch;
}
