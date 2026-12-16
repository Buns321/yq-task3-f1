#ifndef _WHEEL_TB6612
#define _WHEEL_TB6612

#include "encoder_dev.h"
#include "pwm_dev.h"
#include "stm32f1xx_hal.h"
#include <stdbool.h>

typedef struct _wheel_dev_ops_t wheel_dev_ops_t;

typedef struct _wheel_tb6612_pins_t {
  GPIO_TypeDef *in1_port;
  uint16_t in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t in2_pin;
  GPIO_TypeDef *stby_port;
  uint16_t stby_pin;
} wheel_tb6612_pins_t;

typedef struct _wheel_dev_t {
  const char *name;
  pwm_dev_t *hpwm;
  encoder_dev_t *henc;
  wheel_tb6612_pins_t pins;
  const wheel_dev_ops_t *ops;
  float power; /* [-1.0f, 1.0f] */
  bool enabled;
} wheel_dev_t;

typedef struct _wheel_dev_ops_t {
  void (*set_power)(wheel_dev_t *this, float power);
  void (*brake)(wheel_dev_t *this);
  void (*coast)(wheel_dev_t *this);
  void (*enable)(wheel_dev_t *this, bool enable);
  float (*get_power)(wheel_dev_t *this);
  uint32_t (*get_counter)(wheel_dev_t *this);
  int32_t (*get_speed)(wheel_dev_t *this);
  int32_t (*get_total_cnt)(wheel_dev_t *this);
  void (*reset_total_cnt)(wheel_dev_t *this);
} wheel_dev_ops_t;

HAL_StatusTypeDef Dev_Wheel_TB6612_Init(
  wheel_dev_t *this,
  const char *name,
  pwm_dev_t *hpwm,
  encoder_dev_t *henc,
  const wheel_tb6612_pins_t *pins);

#endif // _WHEEL_TB6612
