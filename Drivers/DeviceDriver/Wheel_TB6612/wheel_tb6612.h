#ifndef WHEEL_TB6612_H
#define WHEEL_TB6612_H

#include "encoder_dev.h"
#include "pwm_dev.h"
#include "dev_hal.h"
#include "wheel_base.h"

typedef struct _wheel_tb6612_pins_t {
  GPIO_TypeDef *in1_port;
  GPIO_TypeDef *in2_port;
  GPIO_TypeDef *stby_port;
  uint16_t in1_pin;
  uint16_t in2_pin;
  uint16_t stby_pin;
} wheel_tb6612_pins_t;

/* 仅用于 Dev_Wheel_TB6612_Init 的构造参数包，不再重复缓存在实例内 */
typedef struct _wheel_tb6612_cfg_t {
  pwm_cfg_t pwm_cfg;
  encoder_cfg_t enc_cfg;
  wheel_tb6612_pins_t pins;
} wheel_tb6612_cfg_t;

typedef struct _wheel_tb6612_t {
  wheel_base_t base;        /* 继承抽象车轮基类 (必须为首成员) */
  pwm_dev_t pwm;            /* 唯一 PWM 实例 */
  encoder_dev_t enc;        /* 唯一编码器实例 */
  wheel_tb6612_pins_t pins; /* TB6612 方向与使能引脚 */
} wheel_tb6612_t;

HAL_StatusTypeDef Dev_Wheel_TB6612_Init(
  wheel_tb6612_t *this,
  const char *name,
  const wheel_tb6612_cfg_t *cfg);

#endif // WHEEL_TB6612_H
