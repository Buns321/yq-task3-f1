#ifndef LED_BASE_H
#define LED_BASE_H

#include <stddef.h>

typedef struct _led_base_ops_t led_base_ops_t;

typedef enum _led_status_e {
  LED_ON = 0u,
  LED_OFF,
} led_status_e;

typedef struct _led_base_t {
  const char *name;
  led_status_e status;
  float brightness;
  const led_base_ops_t *ops;
} led_base_t;

typedef struct _led_base_ops_t {
  void (*turn_on)(led_base_t *this);
  void (*turn_off)(led_base_t *this);
  void (*toggle)(led_base_t *this);
  void (*set_brightness)(led_base_t *this, float brightness);
} led_base_ops_t;

void Dev_LED_Base_Init(led_base_t *this, const char *name, const led_base_ops_t *ops);

#endif // LED_BASE_H
