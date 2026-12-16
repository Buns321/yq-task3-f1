#include "led_base.h"

void Dev_LED_Base_Init(led_base_t *this, const char *name, const led_base_ops_t *ops) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->status = LED_OFF;
  this->brightness = 0.0f;
  this->ops = ops;
}
