#include "bsp_tof200c.h"
#include "vl53l0x_api.h"
#include "i2c.h"

#define TOF200C_DEFAULT_I2C_ADDRESS 0x52U
#define TOF200C_SENSOR1_I2C_ADDRESS 0x54U
#define TOF200C_SENSOR2_I2C_ADDRESS 0x56U
#define TOF200C_SENSOR3_I2C_ADDRESS 0x58U
#define TOF200C_SENSOR4_I2C_ADDRESS 0x5AU
#define TOF200C_SENSOR5_I2C_ADDRESS 0x5CU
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

static VL53L0X_Dev_t tof_devices[TOF200C_SENSOR_COUNT];
static const uint8_t tof_i2c_addresses[TOF200C_SENSOR_COUNT] = {
#if (TOF200C_TEST_SENSOR == 1U)
    TOF200C_SENSOR1_I2C_ADDRESS
#elif (TOF200C_TEST_SENSOR == 2U)
    TOF200C_SENSOR2_I2C_ADDRESS
#elif (TOF200C_TEST_SENSOR == 3U)
    TOF200C_SENSOR3_I2C_ADDRESS
#elif (TOF200C_TEST_SENSOR == 4U)
    TOF200C_SENSOR4_I2C_ADDRESS
#elif (TOF200C_TEST_SENSOR == 5U)
    TOF200C_SENSOR5_I2C_ADDRESS
#else
    /* 多路模式：TOF1~TOF5 分别分配 0x54/0x56/0x58/0x5A/0x5C */
    TOF200C_SENSOR1_I2C_ADDRESS,
    TOF200C_SENSOR2_I2C_ADDRESS,
    TOF200C_SENSOR3_I2C_ADDRESS,
    TOF200C_SENSOR4_I2C_ADDRESS,
    TOF200C_SENSOR5_I2C_ADDRESS
#endif
};
static VL53L0X_Error last_error = VL53L0X_ERROR_NONE;
static uint32_t last_hal_error = HAL_I2C_ERROR_NONE;
static const char *last_stage = "idle";
static uint8_t last_sensor = 0U;

/*
 * 按 TOF200C_TEST_SENSOR 选择要驱动哪一路 XSHUT：
 *   1~5：固定驱动对应那一路（单路测试，sensor_index 恒为 0，忽略它）；
 *   0  ：多路模式，按 sensor_index 依次选择 XSHUT1~XSHUT5。
 */
static void set_xshut(uint8_t sensor_index, GPIO_PinState state)
{
#if (TOF200C_TEST_SENSOR == 0U)
    switch (sensor_index) {
    case 0U:
        HAL_GPIO_WritePin(XSHUT1_GPIO_Port, XSHUT1_Pin, state);
        break;
    case 1U:
        HAL_GPIO_WritePin(XSHUT2_GPIO_Port, XSHUT2_Pin, state);
        break;
    case 2U:
        HAL_GPIO_WritePin(XSHUT3_GPIO_Port, XSHUT3_Pin, state);
        break;
    case 3U:
        HAL_GPIO_WritePin(XSHUT4_GPIO_Port, XSHUT4_Pin, state);
        break;
    case 4U:
        HAL_GPIO_WritePin(XSHUT5_GPIO_Port, XSHUT5_Pin, state);
        break;
    default:
        break;
    }
#else
    (void)sensor_index;
#if   (TOF200C_TEST_SENSOR == 1U)
    HAL_GPIO_WritePin(XSHUT1_GPIO_Port, XSHUT1_Pin, state);
#elif (TOF200C_TEST_SENSOR == 2U)
    HAL_GPIO_WritePin(XSHUT2_GPIO_Port, XSHUT2_Pin, state);
#elif (TOF200C_TEST_SENSOR == 3U)
    HAL_GPIO_WritePin(XSHUT3_GPIO_Port, XSHUT3_Pin, state);
#elif (TOF200C_TEST_SENSOR == 4U)
    HAL_GPIO_WritePin(XSHUT4_GPIO_Port, XSHUT4_Pin, state);
#else
    HAL_GPIO_WritePin(XSHUT5_GPIO_Port, XSHUT5_Pin, state);
#endif
#endif
}

static void disable_all_sensors(void)
{
    uint8_t sensor_index;

    for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++) {
        set_xshut(sensor_index, GPIO_PIN_RESET);
    }
}

static HAL_StatusTypeDef map_api_status(uint8_t sensor_index,
                                        const char *stage,
                                        VL53L0X_Error status)
{
    last_sensor = sensor_index;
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
    uint8_t sensor_index;
    VL53L0X_DeviceInfo_t device_info;
    VL53L0X_Error status;

    last_stage = "reset";
    last_error = VL53L0X_ERROR_NONE;
    last_hal_error = HAL_I2C_ERROR_NONE;
    last_sensor = 0U;
    disable_all_sensors();
    HAL_Delay(30U);

    for (sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++) {
        VL53L0X_Dev_t *device = &tof_devices[sensor_index];

        /* Only one sensor is released at a time, so 0x52 is unambiguous. */
        set_xshut(sensor_index, GPIO_PIN_SET);
        HAL_Delay(30U);

        device->I2cDevAddr = TOF200C_DEFAULT_I2C_ADDRESS;
        device->comms_type = 1U;
        device->comms_speed_khz = TOF200C_I2C_SPEED_KHZ;

        last_sensor = sensor_index;
        last_stage = "i2c_probe_default";
        if (HAL_I2C_IsDeviceReady(&hi2c2, TOF200C_DEFAULT_I2C_ADDRESS,
                                  3U, 100U) != HAL_OK) {
            last_error = VL53L0X_ERROR_CONTROL_INTERFACE;
            last_hal_error = HAL_I2C_GetError(&hi2c2);
            disable_all_sensors();
            return HAL_ERROR;
        }

        status = VL53L0X_WrByte(device, 0x88U, 0x00U);
        if (status != VL53L0X_ERROR_NONE) {
            disable_all_sensors();
            return map_api_status(sensor_index, "set_i2c_standard_mode", status);
        }

        status = VL53L0X_SetDeviceAddress(device, tof_i2c_addresses[sensor_index]);
        if (status != VL53L0X_ERROR_NONE) {
            disable_all_sensors();
            return map_api_status(sensor_index, "set_device_address", status);
        }
        device->I2cDevAddr = tof_i2c_addresses[sensor_index];

        last_stage = "i2c_probe_new";
        if (HAL_I2C_IsDeviceReady(&hi2c2, device->I2cDevAddr,
                                  3U, 100U) != HAL_OK) {
            last_error = VL53L0X_ERROR_CONTROL_INTERFACE;
            last_hal_error = HAL_I2C_GetError(&hi2c2);
            disable_all_sensors();
            return HAL_ERROR;
        }

        status = VL53L0X_DataInit(device);
        if (status != VL53L0X_ERROR_NONE) {
            disable_all_sensors();
            return map_api_status(sensor_index, "data_init", status);
        }

        status = VL53L0X_GetDeviceInfo(device, &device_info);
        if (status != VL53L0X_ERROR_NONE) {
            disable_all_sensors();
            return map_api_status(sensor_index, "device_info", status);
        }
    }

    last_error = VL53L0X_ERROR_NONE;
    last_hal_error = HAL_I2C_ERROR_NONE;
    last_stage = "init";
    return HAL_OK;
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

    for (uint8_t sensor_index = 0U; sensor_index < TOF200C_SENSOR_COUNT; sensor_index++) {
        VL53L0X_Dev_t *device = &tof_devices[sensor_index];

        status = VL53L0X_StaticInit(device);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "static_init", status);
        status = VL53L0X_PerformRefCalibration(device, &vhv_settings, &phase_calibration);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "ref_calibration", status);
        status = VL53L0X_PerformRefSpadManagement(device, &reference_spad_count,
                                                   &aperture_spads);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "ref_spad", status);
        status = VL53L0X_SetDeviceMode(device, VL53L0X_DEVICEMODE_SINGLE_RANGING);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "device_mode", status);

        status = VL53L0X_SetLimitCheckEnable(device, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1U);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "sigma_enable", status);
        status = VL53L0X_SetLimitCheckEnable(device, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1U);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "signal_enable", status);
        status = VL53L0X_SetLimitCheckValue(device, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, config->sigma_limit);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "sigma_value", status);
        status = VL53L0X_SetLimitCheckValue(device, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, config->signal_limit);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "signal_value", status);
        status = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(device, config->timing_budget_us);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "timing_budget", status);
        status = VL53L0X_SetVcselPulsePeriod(device, VL53L0X_VCSEL_PERIOD_PRE_RANGE,
                                             config->pre_range_vcsel_period);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "pre_vcsel", status);
        status = VL53L0X_SetVcselPulsePeriod(device, VL53L0X_VCSEL_PERIOD_FINAL_RANGE,
                                             config->final_range_vcsel_period);
        if (status != VL53L0X_ERROR_NONE) return map_api_status(sensor_index, "final_vcsel", status);
    }

    last_error = VL53L0X_ERROR_NONE;
    last_hal_error = HAL_I2C_ERROR_NONE;
    last_stage = "mode";
    return HAL_OK;
}

HAL_StatusTypeDef bsp_tof200c_measure(uint8_t sensor_index,
                                      uint16_t *distance_mm,
                                      uint8_t *range_status)
{
    VL53L0X_RangingMeasurementData_t measurement;
    VL53L0X_Error status;

    if (sensor_index >= TOF200C_SENSOR_COUNT || distance_mm == NULL || range_status == NULL) {
        last_error = VL53L0X_ERROR_INVALID_PARAMS;
        last_stage = "measure_argument";
        last_sensor = sensor_index;
        return HAL_ERROR;
    }

    status = VL53L0X_PerformSingleRangingMeasurement(&tof_devices[sensor_index], &measurement);
    if (status != VL53L0X_ERROR_NONE) {
        return map_api_status(sensor_index, "measure", status);
    }

    *distance_mm = measurement.RangeMilliMeter;
    *range_status = measurement.RangeStatus;
    return map_api_status(sensor_index, "measure", VL53L0X_ERROR_NONE);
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

uint8_t bsp_tof200c_last_sensor(void)
{
    return last_sensor;
}

/**
 * @brief  I2C2 总线复位
 *         从机（VL53L0X）在传输中途被打断时可能一直把 SDA 拉低，之后所有事务都超时，
 *         单纯重试 I2C 永远好不了。这里先 DeInit，把 PB10/PB11 当普通开漏 GPIO，
 *         手工打 9 个 SCL 时钟逼从机释放 SDA，再补一个 STOP，最后重新初始化 I2C2。
 */
void bsp_tof200c_bus_recover(void)
{
    GPIO_InitTypeDef gpio_init;
    uint8_t i;

    HAL_I2C_DeInit(&hi2c2);

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio_init.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    gpio_init.Mode = GPIO_MODE_OUTPUT_OD;
    gpio_init.Pull = GPIO_PULLUP;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* 释放 SDA，然后用 SCL 打 9 个时钟 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    for (i = 0U; i < 9U; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_Delay(1U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_Delay(1U);
    }

    /* 手工 STOP：SCL 高电平期间 SDA 由低变高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    HAL_Delay(1U);

    MX_I2C2_Init();

    last_error = VL53L0X_ERROR_NONE;
    last_hal_error = HAL_I2C_ERROR_NONE;
    last_stage = "bus_recover";
}
