#ifndef PWM_DEV_H
#define PWM_DEV_H

#include "dev_hal.h"
#include <stdbool.h>

typedef struct _pwm_dev_ops_t pwm_dev_ops_t;

typedef struct _pwm_cfg_t {
  TIM_HandleTypeDef *htim;
  uint32_t channel;
} pwm_cfg_t;

typedef struct _pwm_dev_t {
  const char *name;
  pwm_cfg_t cfg;
  const pwm_dev_ops_t *ops;
  uint32_t compare_cnt; /* 定时器比较值 (cnt) */
  float duty;           /* 归一化占空比 [0.0f, 1.0f] */
  bool started;
} pwm_dev_t;

typedef struct _pwm_dev_ops_t {
  HAL_StatusTypeDef (*start)(pwm_dev_t *this);
  HAL_StatusTypeDef (*stop)(pwm_dev_t *this);
  void (*set_duty)(pwm_dev_t *this, float duty);
  void (*set_compare_cnt)(pwm_dev_t *this, uint32_t compare_cnt);
  float (*get_duty)(pwm_dev_t *this);
  uint32_t (*get_period_cnt)(pwm_dev_t *this);
} pwm_dev_ops_t;

HAL_StatusTypeDef Dev_PWM_Init(pwm_dev_t *this, const char *name, const pwm_cfg_t *cfg);

#endif // PWM_DEV_H
