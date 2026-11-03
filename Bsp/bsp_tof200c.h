#ifndef BSP_TOF200C_H
#define BSP_TOF200C_H

#include "main.h"
#include "vl53l0x_api.h"

typedef enum {
    TOF200C_MODE_DEFAULT = 0,
    TOF200C_MODE_HIGH_ACCURACY,
    TOF200C_MODE_LONG_RANGE,
    TOF200C_MODE_HIGH_SPEED
} TOF200C_Mode;

#define TOF200C_SENSOR_COUNT 5U

HAL_StatusTypeDef bsp_tof200c_init(void);
HAL_StatusTypeDef bsp_tof200c_set_mode(TOF200C_Mode mode);
HAL_StatusTypeDef bsp_tof200c_measure(uint8_t sensor_index,
                                      uint16_t *distance_mm,
                                      uint8_t *range_status);
VL53L0X_Error bsp_tof200c_last_error(void);
uint32_t bsp_tof200c_last_hal_error(void);
const char *bsp_tof200c_last_stage(void);
uint8_t bsp_tof200c_last_sensor(void);

#endif
