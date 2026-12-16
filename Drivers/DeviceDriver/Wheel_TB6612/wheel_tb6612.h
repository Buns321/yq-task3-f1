#ifndef _WHEEL_TB6612
#define _WHEEL_TB6612

#include "encoder_dev.h"
#include "pwm_dev.h"
#include "stm32f1xx_hal.h"
#include "wheel_base.h"

typedef struct _wheel_tb6612_pins_t {
  GPIO_TypeDef *in1_port;
  uint16_t in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t in2_pin;
  GPIO_TypeDef *stby_port;
  uint16_t stby_pin;
} wheel_tb6612_pins_t;

typedef struct _wheel_tb6612_t {
  wheel_base_t base;
  pwm_dev_t *hpwm;
  encoder_dev_t *henc;
  wheel_tb6612_pins_t pins;
} wheel_tb6612_t;

HAL_StatusTypeDef Dev_Wheel_TB6612_Init(
  wheel_tb6612_t *this,
  const char *name,
  pwm_dev_t *hpwm,
  encoder_dev_t *henc,
  const wheel_tb6612_pins_t *pins,
  ctrl_base_t *vel_ctrl,
  ctrl_base_t *pos_ctrl,
  const wheel_ctrl_cfg_t *ctrl_cfg);

#endif // _WHEEL_TB6612
