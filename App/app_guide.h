#ifndef __APP_GUIDE_H__
#define __APP_GUIDE_H__

#include "main.h"
#include "bsp_tof200c.h"

/* 有效测距范围（单位 mm）：只有测距结果落在这个区间内的才算"找到敌人" */
#define TOF200C_ENEMY_MIN_DISTANCE_MM 35U
#define TOF200C_ENEMY_MAX_DISTANCE_MM 500U

/* 测距一阶低通滤波（指数滑动平均）：新值权重 = 1 / 2^TOF200C_LPF_SHIFT */
#define TOF200C_LPF_SHIFT      1U    
#define TOF200C_LPF_RESET_MM   400U  /* 原始值与滤波值相差超过它就直接重置，避免严重滞后 */

/* 单路测距信息：enemy_found 就是"是否找到敌人"的标志位 */
typedef struct {
    uint16_t distance_mm;   /* 低通滤波后的距离（测量无效时为原始值） */
    uint8_t  range_status;  /* VL53L0X 的 RangeStatus，0 表示本次测量有效 */
    uint8_t  enemy_found;   /* 1：距离在 30~300mm 且测量有效，认为该方向有敌人 */
} tof200c_enemy_info_t;

extern volatile tof200c_enemy_info_t tof200c_enemy_info[TOF200C_SENSOR_COUNT];

/* 测距任务状态（与 ERCC 参考工程一致，供串口调试打印诊断信息） */
extern volatile HAL_StatusTypeDef tof200c_app_status;                          /* 整轮状态：HAL_BUSY/HAL_OK/HAL_ERROR */
extern volatile HAL_StatusTypeDef tof200c_sensor_status[TOF200C_SENSOR_COUNT]; /* 单路状态 */

#endif
