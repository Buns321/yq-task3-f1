#ifndef DISPLAY_BASE_H
#define DISPLAY_BASE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct _display_base_ops_t display_base_ops_t;

typedef enum _display_status_e {
  DISPLAY_ON = 0u,
  DISPLAY_OFF,
} display_status_e;

typedef struct _display_base_t {
  const char *name;
  display_status_e status;
  float brightness;
  const display_base_ops_t *ops;
} display_base_t;

typedef struct _display_base_ops_t {
  void (*clr)(display_base_t *this);
  void (*update)(display_base_t *this);
  void (*turn_on)(display_base_t *this);
  void (*turn_off)(display_base_t *this);
  void (*set_brightness)(display_base_t *this, float brightness);
  void (*set_point)(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y);
  void (*draw_line)(display_base_t *this, bool is_color_white, uint8_t a_x, uint8_t a_y, uint8_t b_x, uint8_t b_y);
  void (*draw_clc)(display_base_t *this, bool is_color_white, uint8_t o_x, uint8_t o_y, uint8_t r, bool is_filled);
  void (*show_hex)(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y, uint32_t num, uint8_t len);
  void (*show_dec)(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y, int32_t num, uint8_t len);
} display_base_ops_t;

void Dev_Display_Base_Init(display_base_t *this, const char *name, const display_base_ops_t *ops);

#endif // DISPLAY_BASE_H
