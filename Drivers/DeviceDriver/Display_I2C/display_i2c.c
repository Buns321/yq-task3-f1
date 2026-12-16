#include "display_i2c.h"
#include <string.h>

#define OLED_I2C_TIMEOUT                100u

/* I2C 控制字节 */
#define OLED_CTRL_CMD                   0x00u
#define OLED_CTRL_DATA                  0x40u

/* OLED 指令宏定义 */
#define OLED_CMD_DISPLAY_OFF            0xAEu
#define OLED_CMD_DISPLAY_ON             0xAFu
#define OLED_CMD_SET_DISPLAY_CLK_DIV    0xD5u
#define OLED_CMD_SET_MULTIPLEX_RATIO    0xA8u
#define OLED_CMD_SET_DISPLAY_OFFSET     0xD3u
#define OLED_CMD_SET_START_LINE         0x40u
#define OLED_CMD_SET_SEG_REMAP_NORMAL   0xA1u
#define OLED_CMD_SET_COM_SCAN_DEC       0xC8u
#define OLED_CMD_SET_COM_PINS           0xDAu
#define OLED_CMD_SET_CONTRAST           0x81u
#define OLED_CMD_SET_PRECHARGE          0xD9u
#define OLED_CMD_SET_VCOMH_DESELECT     0xDBu
#define OLED_CMD_ENTIRE_DISPLAY_RESUME  0xA4u
#define OLED_CMD_SET_NORMAL_DISPLAY     0xA6u
#define OLED_CMD_SET_CHARGE_PUMP        0x8Du
#define OLED_CMD_SET_PAGE_ADDR          0xB0u
#define OLED_CMD_SET_COL_HIGH           0x10u
#define OLED_CMD_SET_COL_LOW            0x00u

/* OLED 初始化参数宏定义 */
#define OLED_VAL_DISPLAY_CLK_DIV        0x80u
#define OLED_VAL_MULTIPLEX_RATIO        0x3Fu
#define OLED_VAL_DISPLAY_OFFSET         0x00u
#define OLED_VAL_COM_PINS               0x12u
#define OLED_VAL_CONTRAST_DEFAULT       0xCFu
#define OLED_VAL_PRECHARGE              0xF1u
#define OLED_VAL_VCOMH_DESELECT         0x30u
#define OLED_VAL_CHARGE_PUMP_ON         0x14u

/* 8x8 字库定义（列行式，低位在上，用于 show_hex / show_dec） */
#define OLED_FONT_W                     8u
#define OLED_FONT_H                     8u
#define OLED_FONT_IDX_MINUS             16u

static const uint8_t oled_font_8x8[][OLED_FONT_W] = {
  {0x3Eu, 0x7Fu, 0x51u, 0x49u, 0x45u, 0x7Fu, 0x3Eu, 0x00u}, /* '0' */
  {0x00u, 0x40u, 0x42u, 0x7Fu, 0x7Fu, 0x40u, 0x40u, 0x00u}, /* '1' */
  {0x62u, 0x73u, 0x59u, 0x49u, 0x49u, 0x4Fu, 0x46u, 0x00u}, /* '2' */
  {0x22u, 0x63u, 0x49u, 0x49u, 0x49u, 0x7Fu, 0x36u, 0x00u}, /* '3' */
  {0x10u, 0x18u, 0x1Cu, 0x16u, 0x7Fu, 0x7Fu, 0x10u, 0x00u}, /* '4' */
  {0x27u, 0x67u, 0x45u, 0x45u, 0x45u, 0x7Du, 0x39u, 0x00u}, /* '5' */
  {0x3Cu, 0x7Eu, 0x4Bu, 0x49u, 0x49u, 0x79u, 0x30u, 0x00u}, /* '6' */
  {0x03u, 0x03u, 0x71u, 0x79u, 0x0Du, 0x07u, 0x03u, 0x00u}, /* '7' */
  {0x36u, 0x7Fu, 0x49u, 0x49u, 0x49u, 0x7Fu, 0x36u, 0x00u}, /* '8' */
  {0x06u, 0x4Fu, 0x49u, 0x49u, 0x69u, 0x3Fu, 0x1Eu, 0x00u}, /* '9' */
  {0x7Cu, 0x7Eu, 0x13u, 0x11u, 0x13u, 0x7Eu, 0x7Cu, 0x00u}, /* 'A' */
  {0x7Fu, 0x7Fu, 0x49u, 0x49u, 0x49u, 0x7Fu, 0x36u, 0x00u}, /* 'B' */
  {0x3Eu, 0x7Fu, 0x41u, 0x41u, 0x41u, 0x63u, 0x22u, 0x00u}, /* 'C' */
  {0x7Fu, 0x7Fu, 0x41u, 0x41u, 0x63u, 0x3Eu, 0x1Cu, 0x00u}, /* 'D' */
  {0x7Fu, 0x7Fu, 0x49u, 0x49u, 0x49u, 0x41u, 0x41u, 0x00u}, /* 'E' */
  {0x7Fu, 0x7Fu, 0x09u, 0x09u, 0x09u, 0x01u, 0x01u, 0x00u}, /* 'F' */
  {0x00u, 0x08u, 0x08u, 0x08u, 0x08u, 0x08u, 0x00u, 0x00u}, /* '-' */
};

static void _clr(display_base_t *this) {
  display_i2c_t *self = (display_i2c_t *)this;
  memset(self->video_memory, 0x00, sizeof(self->video_memory));
}

static void _update(display_base_t *this) {
  display_i2c_t *self = (display_i2c_t *)this;
  uint8_t tx_buf[DISPLAY_W + 1];
  tx_buf[0] = OLED_CTRL_DATA;

  for (uint8_t page = 0; page < DISPLAY_PAGES; page++) {
    uint8_t cursor_cmd[] = {
      OLED_CTRL_CMD,
      (uint8_t)(OLED_CMD_SET_PAGE_ADDR | page),
      OLED_CMD_SET_COL_HIGH | 0x00u,
      OLED_CMD_SET_COL_LOW | 0x00u,
    };
    HAL_I2C_Master_Transmit(self->cfg.hi2c, self->cfg.dev_addr, cursor_cmd, sizeof(cursor_cmd), OLED_I2C_TIMEOUT);

    memcpy(&tx_buf[1], self->video_memory[page], DISPLAY_W);
    HAL_I2C_Master_Transmit(self->cfg.hi2c, self->cfg.dev_addr, tx_buf, sizeof(tx_buf), OLED_I2C_TIMEOUT);
  }
}

static void _turn_on(display_base_t *this) {
  display_i2c_t *self = (display_i2c_t *)this;
  uint8_t cmd[] = {OLED_CTRL_CMD, OLED_CMD_DISPLAY_ON};
  HAL_I2C_Master_Transmit(self->cfg.hi2c, self->cfg.dev_addr, cmd, sizeof(cmd), OLED_I2C_TIMEOUT);
  this->status = DISPLAY_ON;
}

static void _turn_off(display_base_t *this) {
  display_i2c_t *self = (display_i2c_t *)this;
  uint8_t cmd[] = {OLED_CTRL_CMD, OLED_CMD_DISPLAY_OFF};
  HAL_I2C_Master_Transmit(self->cfg.hi2c, self->cfg.dev_addr, cmd, sizeof(cmd), OLED_I2C_TIMEOUT);
  this->status = DISPLAY_OFF;
}

static void _set_brightness(display_base_t *this, float brightness) {
  display_i2c_t *self = (display_i2c_t *)this;
  if (brightness < 0.0f) {
    brightness = 0.0f;
  } else if (brightness > 1.0f) {
    brightness = 1.0f;
  }

  uint8_t contrast = (uint8_t)(brightness * 255.0f + 0.5f);
  uint8_t cmd[] = {OLED_CTRL_CMD, OLED_CMD_SET_CONTRAST, contrast};
  HAL_I2C_Master_Transmit(self->cfg.hi2c, self->cfg.dev_addr, cmd, sizeof(cmd), OLED_I2C_TIMEOUT);
  this->brightness = brightness;
}

static void _set_point(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y) {
  display_i2c_t *self = (display_i2c_t *)this;
  if (x >= DISPLAY_W || y >= DISPLAY_H) {
    return;
  }

  if (is_color_white) {
    self->video_memory[y / 8][x] |= (uint8_t)(0x01u << (y % 8));
  } else {
    self->video_memory[y / 8][x] &= (uint8_t)~(0x01u << (y % 8));
  }
}

static void _draw_line(display_base_t *this, bool is_color_white, uint8_t a_x, uint8_t a_y, uint8_t b_x, uint8_t b_y) {
  int16_t x0 = a_x;
  int16_t y0 = a_y;
  int16_t x1 = b_x;
  int16_t y1 = b_y;

  int16_t dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
  int16_t dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = dx - dy;

  while (1) {
    _set_point(this, is_color_white, (uint8_t)x0, (uint8_t)y0);
    if (x0 == x1 && y0 == y1) {
      break;
    }
    int16_t e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }
}

static void _draw_clc(display_base_t *this, bool is_color_white, uint8_t o_x, uint8_t o_y, uint8_t r, bool is_filled) {
  int16_t cx = o_x;
  int16_t cy = o_y;
  int16_t x = 0;
  int16_t y = r;
  int16_t d = 1 - r;

  while (x <= y) {
    if (is_filled) {
      for (int16_t px = cx - x; px <= cx + x; px++) {
        if (px >= 0 && px < DISPLAY_W) {
          if (cy + y >= 0 && cy + y < DISPLAY_H) {
            _set_point(this, is_color_white, (uint8_t)px, (uint8_t)(cy + y));
          }
          if (cy - y >= 0 && cy - y < DISPLAY_H) {
            _set_point(this, is_color_white, (uint8_t)px, (uint8_t)(cy - y));
          }
        }
      }
      for (int16_t px = cx - y; px <= cx + y; px++) {
        if (px >= 0 && px < DISPLAY_W) {
          if (cy + x >= 0 && cy + x < DISPLAY_H) {
            _set_point(this, is_color_white, (uint8_t)px, (uint8_t)(cy + x));
          }
          if (cy - x >= 0 && cy - x < DISPLAY_H) {
            _set_point(this, is_color_white, (uint8_t)px, (uint8_t)(cy - x));
          }
        }
      }
    } else {
      const int16_t pts[8][2] = {
        {cx + x, cy + y}, {cx - x, cy + y},
        {cx + x, cy - y}, {cx - x, cy - y},
        {cx + y, cy + x}, {cx - y, cy + x},
        {cx + y, cy - x}, {cx - y, cy - x},
      };
      for (uint8_t i = 0; i < 8; i++) {
        if (pts[i][0] >= 0 && pts[i][0] < DISPLAY_W && pts[i][1] >= 0 && pts[i][1] < DISPLAY_H) {
          _set_point(this, is_color_white, (uint8_t)pts[i][0], (uint8_t)pts[i][1]);
        }
      }
    }

    x++;
    if (d < 0) {
      d += 2 * x + 1;
    } else {
      y--;
      d += 2 * (x - y) + 1;
    }
  }
}

static void _draw_glyph_8x8(display_base_t *this, bool is_color_white, uint16_t x, uint16_t y, uint8_t idx) {
  const uint8_t *glyph = oled_font_8x8[idx];
  for (uint8_t col = 0; col < OLED_FONT_W; col++) {
    uint16_t px = x + col;
    if (px >= DISPLAY_W) {
      break;
    }
    for (uint8_t row = 0; row < OLED_FONT_H; row++) {
      uint16_t py = y + row;
      if (py >= DISPLAY_H) {
        break;
      }
      bool bit_set = ((glyph[col] & (uint8_t)(0x01u << row)) != 0u);
      _set_point(this, bit_set ? is_color_white : !is_color_white, (uint8_t)px, (uint8_t)py);
    }
  }
}

static void _show_hex(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y, uint32_t num, uint8_t len) {
  if (len == 0u) {
    uint32_t tmp = num;
    len = 1u;
    while (tmp >= 16u) {
      tmp /= 16u;
      len++;
    }
  } else if (len > 8u) {
    len = 8u;
  }

  uint16_t cur_x = x;
  for (uint8_t i = 0; i < len; i++) {
    uint8_t nibble = (uint8_t)((num >> ((len - 1u - i) * 4u)) & 0x0Fu);
    _draw_glyph_8x8(this, is_color_white, cur_x, y, nibble);
    cur_x += OLED_FONT_W;
  }
}

static void _show_dec(display_base_t *this, bool is_color_white, uint8_t x, uint8_t y, int32_t num, uint8_t len) {
  uint16_t cur_x = x;
  uint32_t abs_num;

  if (num < 0) {
    _draw_glyph_8x8(this, is_color_white, cur_x, y, OLED_FONT_IDX_MINUS);
    cur_x += OLED_FONT_W;
    abs_num = (uint32_t)(-(num + 1)) + 1u;
  } else {
    abs_num = (uint32_t)num;
  }

  uint8_t buf[10];
  uint8_t count = 0;
  if (len == 0u) {
    do {
      buf[count++] = (uint8_t)(abs_num % 10u);
      abs_num /= 10u;
    } while (abs_num > 0u);
  } else {
    if (len > 10u) {
      len = 10u;
    }
    for (uint8_t i = 0; i < len; i++) {
      buf[count++] = (uint8_t)(abs_num % 10u);
      abs_num /= 10u;
    }
  }

  for (uint8_t i = count; i > 0u; i--) {
    _draw_glyph_8x8(this, is_color_white, cur_x, y, buf[i - 1u]);
    cur_x += OLED_FONT_W;
  }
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
  .show_hex = _show_hex,
  .show_dec = _show_dec,
};

HAL_StatusTypeDef Dev_Display_I2C_Init(
  display_i2c_t *this, const char *name, const display_i2c_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->hi2c == NULL) {
    return HAL_ERROR;
  }

  Dev_Display_Base_Init(&this->base, name, &ops);
  this->cfg = *cfg;

  HAL_Delay(100);

  uint8_t init_cmds[] = {
    OLED_CTRL_CMD,
    OLED_CMD_DISPLAY_OFF,
    OLED_CMD_SET_DISPLAY_CLK_DIV, OLED_VAL_DISPLAY_CLK_DIV,
    OLED_CMD_SET_MULTIPLEX_RATIO, OLED_VAL_MULTIPLEX_RATIO,
    OLED_CMD_SET_DISPLAY_OFFSET, OLED_VAL_DISPLAY_OFFSET,
    OLED_CMD_SET_START_LINE,
    OLED_CMD_SET_SEG_REMAP_NORMAL,
    OLED_CMD_SET_COM_SCAN_DEC,
    OLED_CMD_SET_COM_PINS, OLED_VAL_COM_PINS,
    OLED_CMD_SET_CONTRAST, OLED_VAL_CONTRAST_DEFAULT,
    OLED_CMD_SET_PRECHARGE, OLED_VAL_PRECHARGE,
    OLED_CMD_SET_VCOMH_DESELECT, OLED_VAL_VCOMH_DESELECT,
    OLED_CMD_ENTIRE_DISPLAY_RESUME,
    OLED_CMD_SET_NORMAL_DISPLAY,
    OLED_CMD_SET_CHARGE_PUMP, OLED_VAL_CHARGE_PUMP_ON,
    OLED_CMD_DISPLAY_ON,
  };
  HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(
    this->cfg.hi2c, this->cfg.dev_addr, init_cmds, sizeof(init_cmds), OLED_I2C_TIMEOUT);
  if (status != HAL_OK) {
    return status;
  }

  this->base.status = DISPLAY_ON;
  this->base.brightness = (float)OLED_VAL_CONTRAST_DEFAULT / 255.0f;

  _clr(&this->base);
  _update(&this->base);
  return HAL_OK;
}
