#ifndef LED_GPIO_H
#define LED_GPIO_H

#include "led_base.h"
#include "stm32f1xx_hal.h"

typedef struct _led_gpio_cfg_t {
  GPIO_TypeDef *port;
  uint16_t pin;
  GPIO_PinState on_at;
} led_gpio_cfg_t;

typedef struct _led_gpio_t {
  led_base_t base;
  led_gpio_cfg_t cfg;
} led_gpio_t;

HAL_StatusTypeDef Dev_LED_GPIO_Init(led_gpio_t *this, const char *name, const led_gpio_cfg_t *cfg);

#endif // LED_GPIO_H
