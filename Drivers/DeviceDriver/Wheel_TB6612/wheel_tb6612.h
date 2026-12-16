#ifndef WHEEL_TB6612_H
#define WHEEL_TB6612_H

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

typedef struct _wheel_tb6612_cfg_t {
  pwm_dev_t *hpwm;
  encoder_dev_t *henc;
  wheel_tb6612_pins_t pins;
  ctrl_base_t *vel_ctrl;     /* 速度内环控制器 (可选，NULL 则仅开环) */
  ctrl_base_t *pos_ctrl;     /* 位置外环控制器 (可选，NULL 则仅单速度环) */
  wheel_ctrl_cfg_t ctrl_cfg; /* 闭环配置 (vel_ctrl != NULL 时生效) */
} wheel_tb6612_cfg_t;

typedef struct _wheel_tb6612_t {
  wheel_base_t base;   /* 继承抽象车轮基类 (必须为首成员) */
  wheel_tb6612_cfg_t cfg;
} wheel_tb6612_t;

HAL_StatusTypeDef Dev_Wheel_TB6612_Init(
  wheel_tb6612_t *this,
  const char *name,
  const wheel_tb6612_cfg_t *cfg);

#endif // WHEEL_TB6612_H
