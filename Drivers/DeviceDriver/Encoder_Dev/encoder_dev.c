#include "encoder_dev.h"

static uint32_t _get_counter(encoder_dev_t *this) {
  return __HAL_TIM_GET_COUNTER(this->htim);
}

static int32_t _get_speed(encoder_dev_t *this) {
  uint32_t dt_ms = (this->sample_period_ms > 0u) ? this->sample_period_ms : 1u;

  uint32_t now_cnt = __HAL_TIM_GET_COUNTER(this->htim);
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(this->htim);

  int32_t delta;
  if (arr == 0xFFFFFFFFu) {
    delta = (int32_t)(now_cnt - this->last_counter);
  } else {
    int32_t range = (int32_t)(arr + 1u);
    int32_t half_range = range / 2;
    delta = (int32_t)now_cnt - (int32_t)this->last_counter;
    if (delta > half_range) {
      delta -= range;
    } else if (delta < -half_range) {
      delta += range;
    }
  }

  this->last_counter = now_cnt;
  this->total_cnt += delta;
  this->speed_cnts = (int32_t)(((int64_t)delta * 1000) / (int64_t)dt_ms);

  return this->speed_cnts;
}

static int32_t _get_total_cnt(encoder_dev_t *this) {
  return this->total_cnt;
}

static void _reset_total_cnt(encoder_dev_t *this) {
  this->total_cnt = 0;
}

static const encoder_dev_ops_t ops = {
  .get_counter = _get_counter,
  .get_speed = _get_speed,
  .get_total_cnt = _get_total_cnt,
  .reset_total_cnt = _reset_total_cnt,
};

HAL_StatusTypeDef Dev_Encoder_Init(
  encoder_dev_t *this, const char *name, TIM_HandleTypeDef *htim, uint32_t channel, uint32_t sample_period_ms) {
  if (this == NULL || htim == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->ops = &ops;
  this->channel = channel;
  this->htim = htim;
  this->sample_period_ms = sample_period_ms;
  this->speed_cnts = 0;
  this->total_cnt = 0;

  HAL_StatusTypeDef status = HAL_TIM_Encoder_Start(htim, channel);
  if (status != HAL_OK) {
    return status;
  }

  this->last_counter = __HAL_TIM_GET_COUNTER(htim);
  this->last_tick_ms = HAL_GetTick();
  return HAL_OK;
}
