//
// Created by LEGION on 2026/11/10.
//

#ifndef MANUAL_CAR_STM32_BLUETOOTH_H
#define MANUAL_CAR_STM32_BLUETOOTH_H

#include "main.h"
#include "usart.h"

void bluetooth_init(void);
uint8_t bluetooth_rx(void);

#endif //MANUAL_CAR_STM32_BLUETOOTH_H