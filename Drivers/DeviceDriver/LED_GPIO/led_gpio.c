#include "led_gpio.h"

static void _turn_on(led_base_t *this) {
  led_gpio_t *self = (led_gpio_t*) this;
  HAL_GPIO_WritePin(self->GPIOx, self->GPIO_Pin, (self->on_at == GPIO_PIN_SET)?GPIO_PIN_SET:GPIO_PIN_RESET);
}

static void _turn_off(led_base_t *this) {
  led_gpio_t *self = (led_gpio_t*) this;
  HAL_GPIO_WritePin(self->GPIOx, self->GPIO_Pin, (self->on_at == GPIO_PIN_SET)?GPIO_PIN_RESET:GPIO_PIN_SET);
}

static void _toggle(led_base_t *this) {
  led_gpio_t *self = (led_gpio_t*) this;
  HAL_GPIO_TogglePin(self->GPIOx, self->GPIO_Pin);
}

static void _set_brightness(led_base_t* this, float brightness) {
  brightness >= 0.5 ? _turn_on(this):_turn_off(this);
}

static const led_base_ops_t ops = {
  .turn_on = _turn_on,
  .turn_off = _turn_off,
  .toggle = _toggle,
  .set_brightness = _set_brightness,
};

void Dev_LED_GPIO_Init(led_gpio_t *this, const char *name, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState on_at) {
  Base_LED_Init(&this->base, name, &ops);
  this->GPIOx = GPIOx;
  this->GPIO_Pin = GPIO_Pin;
  this->on_at = on_at;
}
