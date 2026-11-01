#include "bsp_tof200c.h"
#include "vl53l0x_api.h"
#include "i2c.h"

#define TOF200C_I2C_ADDRESS       0x52U
#define TOF200C_I2C_SPEED_KHZ     400U

typedef struct {
    FixPoint1616_t signal_limit;
    FixPoint1616_t sigma_limit;
    uint32_t timing_budget_us;
    uint8_t pre_range_vcsel_period;
    uint8_t final_range_vcsel_period;
} TOF200C_ModeConfig;

static const TOF200C_ModeConfig mode_config[] = {
    {(FixPoint1616_t)(0.25 * 65536), (FixPoint1616_t)(18 * 65536),  33000U, 14U, 10U},
    {(FixPoint1616_t)(0.25 * 65536), (FixPoint1616_t)(18 * 65536), 200000U, 14U, 10U},
    {(FixPoint1616_t)(0.10 * 65536), (FixPoint1616_t)(60 * 65536),  33000U, 18U, 14U},
    {(FixPoint1616_t)(0.25 * 65536), (FixPoint1616_t)(32 * 65536),  20000U, 14U, 10U}
};

static VL53L0X_Dev_t tof_device;
static VL53L0X_Error last_error = VL53L0X_ERROR_NONE;
static uint32_t last_hal_error = HAL_I2C_ERROR_NONE;
static const char *last_stage = "idle";

static HAL_StatusTypeDef map_api_status(const char *stage, VL53L0X_Error status)
{
    last_error = status;
    last_stage = stage;
    if (status == VL53L0X_ERROR_CONTROL_INTERFACE) {
        last_hal_error = HAL_I2C_GetError(&hi2c2);
    } else if (status == VL53L0X_ERROR_NONE) {
        last_hal_error = HAL_I2C_ERROR_NONE;
    }
    return status == VL53L0X_ERROR_NONE ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef bsp_tof200c_init(void)
{
    VL53L0X_DeviceInfo_t device_info;
    VL53L0X_Error status;

    tof_device.I2cDevAddr = TOF200C_I2C_ADDRESS;
    tof_device.comms_type = 1U;
    tof_device.comms_speed_khz = TOF200C_I2C_SPEED_KHZ;

    HAL_GPIO_WritePin(XSHUT1_GPIO_Port, XSHUT1_Pin, GPIO_PIN_RESET);
    HAL_Delay(30U);
    HAL_GPIO_WritePin(XSHUT1_GPIO_Port, XSHUT1_Pin, GPIO_PIN_SET);
    HAL_Delay(30U);

    last_stage = "i2c_probe";
    if (HAL_I2C_IsDeviceReady(&hi2c2, TOF200C_I2C_ADDRESS, 3U, 100U) != HAL_OK) {
        last_error = VL53L0X_ERROR_CONTROL_INTERFACE;
        last_hal_error = HAL_I2C_GetError(&hi2c2);
        return HAL_ERROR;
    }

    status = VL53L0X_DataInit(&tof_device);
    if (status != VL53L0X_ERROR_NONE) {
        return map_api_status("data_init", status);
    }

    status = VL53L0X_GetDeviceInfo(&tof_device, &device_info);
    return map_api_status("device_info", status);
}

HAL_StatusTypeDef bsp_tof200c_set_mode(TOF200C_Mode mode)
{
    const TOF200C_ModeConfig *config;
    VL53L0X_Error status;
    uint8_t vhv_settings;
    uint8_t phase_calibration;
    uint32_t reference_spad_count;
    uint8_t aperture_spads;

    if ((uint32_t)mode >= (sizeof(mode_config) / sizeof(mode_config[0]))) {
        last_error = VL53L0X_ERROR_INVALID_PARAMS;
        last_stage = "mode_argument";
        return HAL_ERROR;
    }
    config = &mode_config[mode];

    status = VL53L0X_StaticInit(&tof_device);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("static_init", status);
    status = VL53L0X_PerformRefCalibration(&tof_device, &vhv_settings, &phase_calibration);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("ref_calibration", status);
    status = VL53L0X_PerformRefSpadManagement(&tof_device, &reference_spad_count,
                                               &aperture_spads);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("ref_spad", status);
    status = VL53L0X_SetDeviceMode(&tof_device, VL53L0X_DEVICEMODE_SINGLE_RANGING);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("device_mode", status);

    status = VL53L0X_SetLimitCheckEnable(&tof_device, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1U);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("sigma_enable", status);
    status = VL53L0X_SetLimitCheckEnable(&tof_device, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1U);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("signal_enable", status);
    status = VL53L0X_SetLimitCheckValue(&tof_device, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, config->sigma_limit);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("sigma_value", status);
    status = VL53L0X_SetLimitCheckValue(&tof_device, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, config->signal_limit);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("signal_value", status);
    status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(&tof_device, config->timing_budget_us);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("timing_budget", status);
    status = VL53L0X_SetVcselPulsePeriod(&tof_device, VL53L0X_VCSEL_PERIOD_PRE_RANGE,
                                         config->pre_range_vcsel_period);
    if (status != VL53L0X_ERROR_NONE) return map_api_status("pre_vcsel", status);
    status = VL53L0X_SetVcselPulsePeriod(&tof_device, VL53L0X_VCSEL_PERIOD_FINAL_RANGE,
                                         config->final_range_vcsel_period);
    return map_api_status("final_vcsel", status);
}

HAL_StatusTypeDef bsp_tof200c_measure(uint16_t *distance_mm, uint8_t *range_status)
{
    VL53L0X_RangingMeasurementData_t measurement;
    VL53L0X_Error status;

    if (distance_mm == NULL || range_status == NULL) {
        last_error = VL53L0X_ERROR_INVALID_PARAMS;
        last_stage = "measure_argument";
        return HAL_ERROR;
    }

    status = VL53L0X_PerformSingleRangingMeasurement(&tof_device, &measurement);
    if (status != VL53L0X_ERROR_NONE) {
        return map_api_status("measure", status);
    }

    *distance_mm = measurement.RangeMilliMeter;
    *range_status = measurement.RangeStatus;
    return map_api_status("measure", VL53L0X_ERROR_NONE);
}

VL53L0X_Error bsp_tof200c_last_error(void)
{
    return last_error;
}

uint32_t bsp_tof200c_last_hal_error(void)
{
    return last_hal_error;
}

const char *bsp_tof200c_last_stage(void)
{
    return last_stage;
}
