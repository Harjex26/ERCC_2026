#ifndef __APP_GUIDE_H__
#define __APP_GUIDE_H__

#include "main.h"
#include "bsp_tof200c.h"

extern volatile uint16_t tof200c_distance_mm[TOF200C_SENSOR_COUNT];
extern volatile uint8_t tof200c_range_status[TOF200C_SENSOR_COUNT];
extern volatile HAL_StatusTypeDef tof200c_sensor_status[TOF200C_SENSOR_COUNT];
extern volatile HAL_StatusTypeDef tof200c_app_status;

#endif


