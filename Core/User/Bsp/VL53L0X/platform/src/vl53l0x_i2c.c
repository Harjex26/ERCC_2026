#include "vl53l0x_i2c.h"
#include "i2c.h"

#define VL53L0X_I2C_TIMEOUT_MS 100U

static HAL_StatusTypeDef vl53l0x_write(uint8_t address, uint8_t index,
                                       uint8_t *data, uint16_t count)
{
    return HAL_I2C_Mem_Write(&hi2c2, address, index, I2C_MEMADD_SIZE_8BIT,
                             data, count, VL53L0X_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef vl53l0x_read(uint8_t address, uint8_t index,
                                      uint8_t *data, uint16_t count)
{
    return HAL_I2C_Mem_Read(&hi2c2, address, index, I2C_MEMADD_SIZE_8BIT,
                            data, count, VL53L0X_I2C_TIMEOUT_MS);
}

uint8_t VL53L0X_write_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint32_t count)
{
    if (pdata == NULL || count == 0U || count >= VL53L0X_MAX_I2C_XFER_SIZE) {
        return STATUS_FAIL;
    }
    return vl53l0x_write(address, index, pdata, (uint16_t)count) == HAL_OK ? STATUS_OK : STATUS_FAIL;
}

uint8_t VL53L0X_read_multi(uint8_t address, uint8_t index, uint8_t *pdata, uint32_t count)
{
    if (pdata == NULL || count == 0U || count >= VL53L0X_MAX_I2C_XFER_SIZE) {
        return STATUS_FAIL;
    }
    return vl53l0x_read(address, index, pdata, (uint16_t)count) == HAL_OK ? STATUS_OK : STATUS_FAIL;
}

uint8_t VL53L0X_write_byte(uint8_t address, uint8_t index, uint8_t data)
{
    return VL53L0X_write_multi(address, index, &data, 1U);
}

uint8_t VL53L0X_write_word(uint8_t address, uint8_t index, uint16_t data)
{
    uint8_t buffer[2] = {(uint8_t)(data >> 8), (uint8_t)data};
    return VL53L0X_write_multi(address, index, buffer, sizeof(buffer));
}

uint8_t VL53L0X_write_dword(uint8_t address, uint8_t index, uint32_t data)
{
    uint8_t buffer[4] = {
        (uint8_t)(data >> 24), (uint8_t)(data >> 16),
        (uint8_t)(data >> 8), (uint8_t)data
    };
    return VL53L0X_write_multi(address, index, buffer, sizeof(buffer));
}

uint8_t VL53L0X_read_byte(uint8_t address, uint8_t index, uint8_t *pdata)
{
    return VL53L0X_read_multi(address, index, pdata, 1U);
}

uint8_t VL53L0X_read_word(uint8_t address, uint8_t index, uint16_t *pdata)
{
    uint8_t buffer[2];
    uint8_t status;

    if (pdata == NULL) {
        return STATUS_FAIL;
    }
    status = VL53L0X_read_multi(address, index, buffer, sizeof(buffer));
    if (status == STATUS_OK) {
        *pdata = ((uint16_t)buffer[0] << 8) | buffer[1];
    }
    return status;
}

uint8_t VL53L0X_read_dword(uint8_t address, uint8_t index, uint32_t *pdata)
{
    uint8_t buffer[4];
    uint8_t status;

    if (pdata == NULL) {
        return STATUS_FAIL;
    }
    status = VL53L0X_read_multi(address, index, buffer, sizeof(buffer));
    if (status == STATUS_OK) {
        *pdata = ((uint32_t)buffer[0] << 24) | ((uint32_t)buffer[1] << 16) |
                 ((uint32_t)buffer[2] << 8) | buffer[3];
    }
    return status;
}
