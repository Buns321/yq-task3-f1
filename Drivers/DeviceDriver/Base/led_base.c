#include "led_base.h"

void Base_LED_Init(led_base_t *this, const char *name, const led_base_ops_t *ops) {
  this->status = LED_OFF;
  this->brightness = 0.0;
  this->name = name;
  this->ops = ops;
}
