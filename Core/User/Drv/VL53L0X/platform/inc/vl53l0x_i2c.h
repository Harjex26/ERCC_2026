#ifndef VL53L0X_I2C_H
#define VL53L0X_I2C_H

#include <stdint.h>

int32_t VL53L0X_write_multi(uint8_t address, uint8_t index,
                            uint8_t *data, uint16_t count);
int32_t VL53L0X_read_multi(uint8_t address, uint8_t index,
                           uint8_t *data, uint16_t count);
int32_t VL53L0X_write_byte(uint8_t address, uint8_t index, uint8_t data);
int32_t VL53L0X_write_word(uint8_t address, uint8_t index, uint16_t data);
int32_t VL53L0X_write_dword(uint8_t address, uint8_t index, uint32_t data);
int32_t VL53L0X_read_byte(uint8_t address, uint8_t index, uint8_t *data);
int32_t VL53L0X_read_word(uint8_t address, uint8_t index, uint16_t *data);
int32_t VL53L0X_read_dword(uint8_t address, uint8_t index, uint32_t *data);

#endif
