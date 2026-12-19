#ifndef DEV_HAL_H
#define DEV_HAL_H

#include "stm32f1xx_hal.h"

/* 工程统一时间单位: 所有对外时间字段使用 ms, 物理公式内部再换算为 s */
#define DEV_MS_TO_S 0.001f
#define DEV_S_TO_MS 1000.0f

#endif // DEV_HAL_H
