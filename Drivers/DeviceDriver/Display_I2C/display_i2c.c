#include "display_i2c.h"
#include "display_base.h"
#include <string.h>

static void _clr(display_base_t *this) {
}

static void _update(display_base_t *this) {
}

static void _turn_on(display_base_t *this) {
}

static void _turn_off(display_base_t *this) {
}

static void _set_brightness(display_base_t *this, float brightness) {
}

static void _set_point(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y) {
}

static void _draw_line(display_base_t *this, bool is_color_white, uint8_t a_x, uint8_t a_y, uint8_t b_x, uint8_t b_y) {
}

static void _draw_clc(display_base_t *this, bool is_color_white, uint8_t o_x, uint8_t o_y, uint8_t r, bool is_filled) {
}

static const display_base_ops_t ops = {
  .clr = _clr,
  .update = _update,
  .turn_on = _turn_on,
  .turn_off = _turn_off,
  .set_brightness = _set_brightness,
  .set_point = _set_point,
  .draw_line = _draw_line,
  .draw_clc = _draw_clc,
};

void Dev_Display_I2C_Init(display_i2c_t *this, const char *name, I2C_HandleTypeDef *hi2c, uint16_t dev_addr) {
}
