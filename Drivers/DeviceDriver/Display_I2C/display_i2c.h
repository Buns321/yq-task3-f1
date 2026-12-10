#ifndef _DISPLAY_I2C
#define _DISPLAY_I2C

#include "display_base.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_i2c.h"
#include <stdint.h>

#define DISPLAY_W 128
#define DISPLAY_H 64
#define DISPLAY_PAGES (DISPLAY_H / 8)

typedef struct _display_i2c_t {
  display_base_t base;
  I2C_HandleTypeDef *hi2c;
  uint16_t dev_addr;
  uint8_t video_memory[DISPLAY_PAGES][DISPLAY_W];
} display_i2c_t;

void Dev_Display_I2C_Init(display_i2c_t *this, const char *name, I2C_HandleTypeDef *hi2c, uint16_t dev_addr);

#endif
