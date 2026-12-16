#include "pwm_dev.h"

static uint32_t _max_compare(const pwm_dev_t *this) {
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(this->cfg.htim);
  return (arr < 0xFFFFu) ? (arr + 1u) : arr;
}

static HAL_StatusTypeDef _start(pwm_dev_t *this) {
  HAL_StatusTypeDef status = HAL_TIM_PWM_Start(this->cfg.htim, this->cfg.channel);
  if (status == HAL_OK) {
    this->started = true;
  }
  return status;
}

static HAL_StatusTypeDef _stop(pwm_dev_t *this) {
  HAL_StatusTypeDef status = HAL_TIM_PWM_Stop(this->cfg.htim, this->cfg.channel);
  if (status == HAL_OK) {
    this->started = false;
  }
  return status;
}

static void _set_compare(pwm_dev_t *this, uint32_t compare) {
  uint32_t max_ccr = _max_compare(this);
  if (compare > max_ccr) {
    compare = max_ccr;
  }
  this->compare = compare;
  this->duty = (max_ccr > 0u) ? ((float)compare / (float)max_ccr) : 0.0f;
  __HAL_TIM_SET_COMPARE(this->cfg.htim, this->cfg.channel, compare);
}

static void _set_duty(pwm_dev_t *this, float duty) {
  if (duty < 0.0f) {
    duty = 0.0f;
  } else if (duty > 1.0f) {
    duty = 1.0f;
  }
  uint32_t max_ccr = _max_compare(this);
  uint32_t compare = (uint32_t)(duty * (float)max_ccr + 0.5f);
  if (compare > max_ccr) {
    compare = max_ccr;
  }
  this->duty = duty;
  this->compare = compare;
  __HAL_TIM_SET_COMPARE(this->cfg.htim, this->cfg.channel, compare);
}

static float _get_duty(pwm_dev_t *this) {
  return this->duty;
}

static uint32_t _get_period(pwm_dev_t *this) {
  return __HAL_TIM_GET_AUTORELOAD(this->cfg.htim);
}

static const pwm_dev_ops_t ops = {
  .start = _start,
  .stop = _stop,
  .set_duty = _set_duty,
  .set_compare = _set_compare,
  .get_duty = _get_duty,
  .get_period = _get_period,
};

HAL_StatusTypeDef Dev_PWM_Init(pwm_dev_t *this, const char *name, const pwm_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->htim == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->cfg = *cfg;
  this->ops = &ops;
  this->compare = 0u;
  this->duty = 0.0f;
  this->started = false;

  __HAL_TIM_SET_COMPARE(this->cfg.htim, this->cfg.channel, 0u);
  return _start(this);
}
