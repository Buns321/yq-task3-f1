#include "led_gpio.h"

static void _turn_on(led_base_t *this) {
  led_gpio_t *self = (led_gpio_t *)this;
  HAL_GPIO_WritePin(
    self->cfg.port, self->cfg.pin, (self->cfg.on_at == GPIO_PIN_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  this->status = LED_ON;
  this->brightness = 1.0f;
}

static void _turn_off(led_base_t *this) {
  led_gpio_t *self = (led_gpio_t *)this;
  HAL_GPIO_WritePin(
    self->cfg.port, self->cfg.pin, (self->cfg.on_at == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET);
  this->status = LED_OFF;
  this->brightness = 0.0f;
}

static void _toggle(led_base_t *this) {
  if (this->status == LED_ON) {
    _turn_off(this);
  } else {
    _turn_on(this);
  }
}

static void _set_brightness(led_base_t *this, float brightness) {
  if (brightness >= 0.5f) {
    _turn_on(this);
  } else {
    _turn_off(this);
  }
}

static const led_base_ops_t ops = {
  .turn_on = _turn_on,
  .turn_off = _turn_off,
  .toggle = _toggle,
  .set_brightness = _set_brightness,
};

HAL_StatusTypeDef Dev_LED_GPIO_Init(led_gpio_t *this, const char *name, const led_gpio_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->port == NULL) {
    return HAL_ERROR;
  }

  Dev_LED_Base_Init(&this->base, name, &ops);
  this->cfg = *cfg;
  _turn_off(&this->base);
  return HAL_OK;
}
