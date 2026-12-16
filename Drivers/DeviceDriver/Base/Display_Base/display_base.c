#include "display_base.h"

void Dev_Display_Base_Init(display_base_t *this, const char *name, const display_base_ops_t *ops) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->status = DISPLAY_OFF;
  this->brightness = 0.0f;
  this->ops = ops;
}
