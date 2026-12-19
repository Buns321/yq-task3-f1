#include "pwm_dev.h"

static uint32_t _max_compare_cnt(const pwm_dev_t *this) {
  uint32_t arr_cnt = __HAL_TIM_GET_AUTORELOAD(this->cfg.htim);
  return (arr_cnt < 0xFFFFu) ? (arr_cnt + 1u) : arr_cnt;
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

static void _set_compare_cnt(pwm_dev_t *this, uint32_t compare_cnt) {
  uint32_t max_ccr_cnt = _max_compare_cnt(this);
  if (compare_cnt > max_ccr_cnt) {
    compare_cnt = max_ccr_cnt;
  }
  this->compare_cnt = compare_cnt;
  this->duty = (max_ccr_cnt > 0u) ? ((float)compare_cnt / (float)max_ccr_cnt) : 0.0f;
  __HAL_TIM_SET_COMPARE(this->cfg.htim, this->cfg.channel, compare_cnt);
}

static void _set_duty(pwm_dev_t *this, float duty) {
  if (duty < 0.0f) {
    duty = 0.0f;
  } else if (duty > 1.0f) {
    duty = 1.0f;
  }
  uint32_t max_ccr_cnt = _max_compare_cnt(this);
  uint32_t compare_cnt = (uint32_t)(duty * (float)max_ccr_cnt + 0.5f);
  if (compare_cnt > max_ccr_cnt) {
    compare_cnt = max_ccr_cnt;
  }
  this->duty = duty;
  this->compare_cnt = compare_cnt;
  __HAL_TIM_SET_COMPARE(this->cfg.htim, this->cfg.channel, compare_cnt);
}

static float _get_duty(pwm_dev_t *this) {
  return this->duty;
}

static uint32_t _get_period_cnt(pwm_dev_t *this) {
  return __HAL_TIM_GET_AUTORELOAD(this->cfg.htim);
}

static const pwm_dev_ops_t ops = {
  .start = _start,
  .stop = _stop,
  .set_duty = _set_duty,
  .set_compare_cnt = _set_compare_cnt,
  .get_duty = _get_duty,
  .get_period_cnt = _get_period_cnt,
};

HAL_StatusTypeDef Dev_PWM_Init(pwm_dev_t *this, const char *name, const pwm_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->htim == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->cfg = *cfg;
  this->ops = &ops;
  this->compare_cnt = 0u;
  this->duty = 0.0f;
  this->started = false;

  __HAL_TIM_SET_COMPARE(this->cfg.htim, this->cfg.channel, 0u);
  return _start(this);
}
