#ifndef VL53L0X_I2C_H
#define VL53L0X_I2C_H

#include "stm32f1xx_hal.h"

#define STATUS_OK 0U
#define STATUS_FAIL 1U
#define VL53L0X_MAX_I2C_XFER_SIZE 64U

uint8_t VL53L0X_write_byte(uint8_t address, uint8_t index, uint8_t data);
uint8_t VL53L0X_write_word(uint8_t address, uint8_t index, uint16_t data);
uint8_t VL53L0X_write_dword(uint8_t address, uint8_t index, uint32_t data);
uint8_t VL53L0X_write_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint32_t count);
uint8_t VL53L0X_read_byte(uint8_t address, uint8_t index, uint8_t *pdata);
uint8_t VL53L0X_read_word(uint8_t address, uint8_t index, uint16_t *pdata);
uint8_t VL53L0X_read_dword(uint8_t address, uint8_t index, uint32_t *pdata);
uint8_t VL53L0X_read_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint32_t count);

#endif
