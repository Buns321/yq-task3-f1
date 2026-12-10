#ifndef _LED_BASE
#define _LED_BASE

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
  void (*turn_on)(led_base_t*);
  void (*turn_off)(led_base_t*);
  void (*toggle)(led_base_t*);
  void (*set_brightness)(led_base_t*, float brightness);
} led_base_ops_t;

void Base_LED_Init(led_base_t *this, const char *name, const led_base_ops_t *ops);

#endif // _LED_BASE
