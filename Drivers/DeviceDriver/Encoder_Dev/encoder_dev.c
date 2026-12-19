#include "encoder_dev.h"

static inline float _sanitize_filter_k(float k) {
  return (k <= 0.0f || k > 1.0f) ? 1.0f : k;
}

static void _update(encoder_dev_t *this) {
  uint32_t dt_ms = this->cfg.sample_period_ms;
  if (dt_ms == 0u) {
    return;
  }

  uint32_t now_cnt = __HAL_TIM_GET_COUNTER(this->cfg.htim);
  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(this->cfg.htim);

  int32_t delta;
  if (arr == 0xFFFFFFFFu) {
    delta = (int32_t)(now_cnt - this->last_counter_cnt);
  } else {
    int32_t range = (int32_t)(arr + 1u);
    int32_t half_range = range / 2;
    delta = (int32_t)now_cnt - (int32_t)this->last_counter_cnt;
    if (delta > half_range) {
      delta -= range;
    } else if (delta < -half_range) {
      delta += range;
    }
  }

  this->last_counter_cnt = now_cnt;
  this->total_cnt += delta;
  /* delta (cnt) / dt (ms) -> cnt/s, 乘 DEV_S_TO_MS 换算同量纲 */
  this->speed_cnts = (int32_t)(((int64_t)delta * (int64_t)DEV_S_TO_MS) / (int64_t)dt_ms);
  this->speed_filtered_cnts += this->cfg.speed_filter_k * ((float)this->speed_cnts - this->speed_filtered_cnts);
}

static uint32_t _get_counter_cnt(encoder_dev_t *this) {
  return __HAL_TIM_GET_COUNTER(this->cfg.htim);
}

static int32_t _get_speed_cnts(encoder_dev_t *this) {
  return this->speed_cnts;
}

static float _get_speed_filtered_cnts(encoder_dev_t *this) {
  return this->speed_filtered_cnts;
}

static int32_t _get_total_cnt(encoder_dev_t *this) {
  return this->total_cnt;
}

static float _get_angle_deg(encoder_dev_t *this) {
  if (this->cfg.cnt_per_rev <= 0.0f) {
    return 0.0f;
  }
  return (float)this->total_cnt * (360.0f / this->cfg.cnt_per_rev);
}

static float _get_cnt_per_rev(encoder_dev_t *this) {
  return this->cfg.cnt_per_rev;
}

static void _set_speed_filter_k(encoder_dev_t *this, float k) {
  this->cfg.speed_filter_k = _sanitize_filter_k(k);
}

static void _reset_total_cnt(encoder_dev_t *this) {
  this->total_cnt = 0;
}

static void _reset_filter(encoder_dev_t *this) {
  this->speed_filtered_cnts = 0.0f;
}

static const encoder_dev_ops_t ops = {
  .update = _update,
  .get_counter_cnt = _get_counter_cnt,
  .get_speed_cnts = _get_speed_cnts,
  .get_speed_filtered_cnts = _get_speed_filtered_cnts,
  .get_total_cnt = _get_total_cnt,
  .get_angle_deg = _get_angle_deg,
  .get_cnt_per_rev = _get_cnt_per_rev,
  .set_speed_filter_k = _set_speed_filter_k,
  .reset_total_cnt = _reset_total_cnt,
  .reset_filter = _reset_filter,
};

HAL_StatusTypeDef Dev_Encoder_Init(
  encoder_dev_t *this,
  const char *name,
  const encoder_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->htim == NULL || cfg->sample_period_ms == 0u) {
    return HAL_ERROR;
  }

  this->name = name;
  this->cfg = *cfg;
  this->cfg.cnt_per_rev = (cfg->cnt_per_rev > 0.0f) ? cfg->cnt_per_rev : 0.0f;
  this->cfg.speed_filter_k = _sanitize_filter_k(cfg->speed_filter_k);
  this->ops = &ops;
  this->speed_cnts = 0;
  this->speed_filtered_cnts = 0.0f;
  this->total_cnt = 0;

  HAL_StatusTypeDef status = HAL_TIM_Encoder_Start(this->cfg.htim, this->cfg.channel);
  if (status != HAL_OK) {
    return status;
  }

  this->last_counter_cnt = __HAL_TIM_GET_COUNTER(this->cfg.htim);
  return HAL_OK;
}
