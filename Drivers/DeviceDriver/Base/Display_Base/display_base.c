#include "display_base.h"

void Base_Display_Init(display_base_t *this, const char *name, const display_base_ops_t *ops) {
  this->brightness = 0.0;
  this->status = DISPLAY_OFF;
  this->name = name;
  this->ops = ops;
}
