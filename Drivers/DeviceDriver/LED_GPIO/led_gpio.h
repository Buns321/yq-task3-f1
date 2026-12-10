#ifndef _LED_GPIO
#define _LED_GPIO

#include "led_base.h"
#include "stm32f1xx.h"

typedef struct _led_gpio_t {
  led_base_t base;
  GPIO_TypeDef *GPIOx;
  uint16_t GPIO_Pin;
  GPIO_PinState on_at;
} led_gpio_t;

void Dev_LED_GPIO_Init(led_gpio_t *this, const char *name, GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState on_at);

#endif // _LED_GPIO
