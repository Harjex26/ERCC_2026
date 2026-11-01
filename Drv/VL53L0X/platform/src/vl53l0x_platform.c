#include "vl53l0x_platform.h"

#define VL53L0X_POLLINGDELAY_LOOPNB 250U

static VL53L0X_Error platform_status(int32_t status)
{
    return (status == 0) ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV dev, uint8_t index,
                                 uint8_t *data, uint32_t count)
{
    if ((dev == NULL) || (data == NULL) || (count == 0U) ||
        (count >= VL53L0X_MAX_I2C_XFER_SIZE)) {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }
    return platform_status(VL53L0X_write_multi(dev->I2cDevAddr, index,
                                               data, (uint16_t)count));
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV dev, uint8_t index,
                                uint8_t *data, uint32_t count)
{
    if ((dev == NULL) || (data == NULL) || (count == 0U) ||
        (count >= VL53L0X_MAX_I2C_XFER_SIZE)) {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }
    return platform_status(VL53L0X_read_multi(dev->I2cDevAddr, index,
                                              data, (uint16_t)count));
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV dev, uint8_t index, uint8_t data)
{
    return (dev == NULL) ? VL53L0X_ERROR_INVALID_PARAMS :
           platform_status(VL53L0X_write_byte(dev->I2cDevAddr, index, data));
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV dev, uint8_t index, uint16_t data)
{
    return (dev == NULL) ? VL53L0X_ERROR_INVALID_PARAMS :
           platform_status(VL53L0X_write_word(dev->I2cDevAddr, index, data));
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV dev, uint8_t index, uint32_t data)
{
    return (dev == NULL) ? VL53L0X_ERROR_INVALID_PARAMS :
           platform_status(VL53L0X_write_dword(dev->I2cDevAddr, index, data));
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV dev, uint8_t index,
                                 uint8_t and_data, uint8_t or_data)
{
    uint8_t data;
    VL53L0X_Error status = VL53L0X_RdByte(dev, index, &data);
    if (status != VL53L0X_ERROR_NONE) {
        return status;
    }
    return VL53L0X_WrByte(dev, index, (uint8_t)((data & and_data) | or_data));
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV dev, uint8_t index, uint8_t *data)
{
    return ((dev == NULL) || (data == NULL)) ? VL53L0X_ERROR_INVALID_PARAMS :
           platform_status(VL53L0X_read_byte(dev->I2cDevAddr, index, data));
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV dev, uint8_t index, uint16_t *data)
{
    return ((dev == NULL) || (data == NULL)) ? VL53L0X_ERROR_INVALID_PARAMS :
           platform_status(VL53L0X_read_word(dev->I2cDevAddr, index, data));
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV dev, uint8_t index, uint32_t *data)
{
    return ((dev == NULL) || (data == NULL)) ? VL53L0X_ERROR_INVALID_PARAMS :
           platform_status(VL53L0X_read_dword(dev->I2cDevAddr, index, data));
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV dev)
{
    volatile uint32_t count;
    (void)dev;
    for (count = 0U; count < VL53L0X_POLLINGDELAY_LOOPNB; ++count) {
    }
    return VL53L0X_ERROR_NONE;
}
