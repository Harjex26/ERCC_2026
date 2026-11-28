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

/* ===== 单路测距测试宏 =====
 * TOF200C_TEST_SENSOR = 1~5 ：只启用 XSHUT1~XSHUT5 中对应的那一路，
 *                             用来逐片验证（其余 4 片开机即拉低 XSHUT 保持关机）；
 * TOF200C_TEST_SENSOR = 0   ：5 路全部启用（正常多路模式）。
 * 只需改这一个宏，下面的 TOF200C_SENSOR_COUNT 与驱动/应用代码会自动适配。
 */
#define TOF200C_TEST_SENSOR 0U

#if ((TOF200C_TEST_SENSOR >= 1U) && (TOF200C_TEST_SENSOR <= 5U))
#define TOF200C_SENSOR_COUNT 1U
#else
#define TOF200C_SENSOR_COUNT 5U
#endif

HAL_StatusTypeDef bsp_tof200c_init(void);
HAL_StatusTypeDef bsp_tof200c_set_mode(TOF200C_Mode mode);
HAL_StatusTypeDef bsp_tof200c_measure(uint8_t sensor_index,
                                      uint16_t *distance_mm,
                                      uint8_t *range_status);
VL53L0X_Error bsp_tof200c_last_error(void);
uint32_t bsp_tof200c_last_hal_error(void);
const char *bsp_tof200c_last_stage(void);
uint8_t bsp_tof200c_last_sensor(void);

/* I2C 总线复位：某片从机把 SDA 拉死、后续事务全部超时时调用（内部会重新初始化 I2C2） */
void bsp_tof200c_bus_recover(void);

#endif
