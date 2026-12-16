#ifndef DISPLAY_I2C_H
#define DISPLAY_I2C_H

#include "display_base.h"
#include "stm32f1xx_hal.h"
#include <stdint.h>

#define DISPLAY_W 128
#define DISPLAY_H 64
#define DISPLAY_PAGES (DISPLAY_H / 8)

typedef struct _display_i2c_cfg_t {
  I2C_HandleTypeDef *hi2c;
  uint16_t dev_addr;
} display_i2c_cfg_t;

typedef struct _display_i2c_t {
  display_base_t base;
  display_i2c_cfg_t cfg;
  uint8_t video_memory[DISPLAY_PAGES][DISPLAY_W];
} display_i2c_t;

HAL_StatusTypeDef Dev_Display_I2C_Init(
  display_i2c_t *this, const char *name, const display_i2c_cfg_t *cfg);

#endif // DISPLAY_I2C_H
