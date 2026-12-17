#include "pid_dev.h"

static inline float _absf(float x) {
  return (x < 0.0f) ? -x : x;
}

static inline float _clampf(float x, float min_val, float max_val) {
  if (x < min_val) {
    return min_val;
  }
  if (x > max_val) {
    return max_val;
  }
  return x;
}

static float _calc_d_term(const pid_dev_t *this, float err, float measure, float dt) {
  const pid_cfg_t *cfg = &this->cfg;
  if (cfg->kd == 0.0f) {
    return 0.0f;
  }

  float d_raw;
  if (cfg->d_on_measurement) {
    d_raw = -cfg->kd * (measure - this->prev_measure) / dt;
  } else {
    d_raw = cfg->kd * (err - this->prev_err) / dt;
  }

  if (cfg->d_filter_beta > 0.0f && cfg->d_filter_beta < 1.0f) {
    return (1.0f - cfg->d_filter_beta) * d_raw + cfg->d_filter_beta * this->d_out;
  }
  return d_raw;
}

static float _update_position(pid_dev_t *this, float target, float measure, float err, float ff, float dt) {
  const pid_cfg_t *cfg = &this->cfg;

  /* 首次更新对齐历史值, 避免第一拍产生微分冲击 */
  if (!this->initialized) {
    this->prev_err = err;
    this->prev_measure = measure;
    this->initialized = true;
  }

  /* 比例项 P */
  float p_out = cfg->kp * err;

  /* 微分项 D (支持微分先行 + 不完全微分低通滤波) */
  float d_out = _calc_d_term(this, err, measure, dt);

  /* 积分项 I (梯形积分 + 积分分离 + 遇限削弱抗饱和 + 积分限幅) */
  float i_out = this->i_out;
  if (cfg->ki != 0.0f) {
    bool allow_integrate = true;
    if (cfg->i_sep_threshold > 0.0f && _absf(err) > cfg->i_sep_threshold) {
      allow_integrate = false;
    }

    if (allow_integrate) {
      float delta_i = cfg->ki * 0.5f * (err + this->prev_err) * dt;
      float i_candidate = i_out + delta_i;
      if (cfg->i_limit > 0.0f) {
        i_candidate = _clampf(i_candidate, -cfg->i_limit, cfg->i_limit);
      }

      if (cfg->anti_windup) {
        float raw_out = p_out + i_candidate + d_out + ff;
        bool sat_high = (raw_out > cfg->out_max) && (delta_i > 0.0f);
        bool sat_low = (raw_out < cfg->out_min) && (delta_i < 0.0f);
        if (!sat_high && !sat_low) {
          i_out = i_candidate;
        }
      } else {
        i_out = i_candidate;
      }
    }
  } else {
    i_out = 0.0f;
  }

  if (cfg->i_limit > 0.0f) {
    i_out = _clampf(i_out, -cfg->i_limit, cfg->i_limit);
  }

  /* 叠加前馈、总输出限幅、可选变化率限幅 */
  float out = _clampf(p_out + i_out + d_out + ff, cfg->out_min, cfg->out_max);
  if (cfg->du_max > 0.0f) {
    out = _clampf(out, this->base.out - cfg->du_max, this->base.out + cfg->du_max);
  }

  float delta_out = out - this->base.out;

  this->base.target = target;
  this->base.measure = measure;
  this->base.err = err;
  this->base.out = out;

  this->prev_err = err;
  this->prev_measure = measure;
  this->p_out = p_out;
  this->i_out = i_out;
  this->d_out = d_out;
  this->ff_out = ff;
  this->fb_out = p_out + i_out + d_out;
  this->delta_out = delta_out;

  return out;
}

static float _update_incremental(pid_dev_t *this, float target, float measure, float err, float ff, float dt) {
  const pid_cfg_t *cfg = &this->cfg;
  bool first_tick = !this->initialized;

  if (first_tick) {
    this->prev_err = err;
    this->prev_measure = measure;
    this->initialized = true;
  }

  /* 比例增量 ΔP[k] (首拍从 0 起步等价 Kp*e[0], 后续为 Kp*(e[k] - e[k-1])) */
  float dp = first_tick ? (cfg->kp * err) : (cfg->kp * (err - this->prev_err));

  /* 积分增量 ΔI[k] (梯形积分 + 积分分离) */
  float di = 0.0f;
  if (cfg->ki != 0.0f) {
    bool allow_integrate = true;
    if (cfg->i_sep_threshold > 0.0f && _absf(err) > cfg->i_sep_threshold) {
      allow_integrate = false;
    }
    if (allow_integrate) {
      di = cfg->ki * 0.5f * (err + this->prev_err) * dt;
    }
  }

  /* 微分增量 ΔD[k] = D[k] - D[k-1] (兼容微分先行与不完全微分低通滤波) */
  float d_new = _calc_d_term(this, err, measure, dt);
  float dd = d_new - this->d_out;

  /* 合成控制增量并做可选单拍变化率限幅 */
  float du = dp + di + dd;
  if (cfg->du_max > 0.0f) {
    du = _clampf(du, -cfg->du_max, cfg->du_max);
  }

  /* 反馈累加器独立于前馈 ff (避免 ff 被反复累加) */
  float fb_candidate = this->fb_out + du;
  float fb_out = fb_candidate;

  if (cfg->anti_windup) {
    float fb_max = cfg->out_max - ff;
    float fb_min = cfg->out_min - ff;
    if (fb_candidate > fb_max && du > 0.0f) {
      fb_out = (this->fb_out < fb_max) ? fb_max : this->fb_out;
    } else if (fb_candidate < fb_min && du < 0.0f) {
      fb_out = (this->fb_out > fb_min) ? fb_min : this->fb_out;
    }
  }

  /* 叠加前馈并做总输出限幅 */
  float out = _clampf(fb_out + ff, cfg->out_min, cfg->out_max);

  this->base.target = target;
  this->base.measure = measure;
  this->base.err = err;
  this->base.out = out;

  this->prev_err = err;
  this->prev_measure = measure;
  this->p_out = dp;
  this->i_out = di;
  this->d_out = d_new;
  this->ff_out = ff;
  this->fb_out = fb_out;
  this->delta_out = du;

  return out;
}

static float _update_ff(ctrl_base_t *this, float target, float measure, float ff) {
  pid_dev_t *self = (pid_dev_t *)this;
  const pid_cfg_t *cfg = &self->cfg;
  float dt = cfg->dt;

  if (dt <= 0.0f) {
    return self->base.out;
  }

  /* 计算误差并处理误差死区 */
  float err = target - measure;
  if (cfg->deadband > 0.0f && _absf(err) <= cfg->deadband) {
    err = 0.0f;
  }

  if (cfg->mode == PID_MODE_INCREMENTAL) {
    return _update_incremental(self, target, measure, err, ff, dt);
  }
  return _update_position(self, target, measure, err, ff, dt);
}

static float _update(ctrl_base_t *this, float target, float measure) {
  return _update_ff(this, target, measure, 0.0f);
}

static void _reset(ctrl_base_t *this) {
  pid_dev_t *self = (pid_dev_t *)this;

  self->base.target = 0.0f;
  self->base.measure = 0.0f;
  self->base.err = 0.0f;
  self->base.out = 0.0f;

  self->prev_err = 0.0f;
  self->prev_measure = 0.0f;
  self->p_out = 0.0f;
  self->i_out = 0.0f;
  self->d_out = 0.0f;
  self->ff_out = 0.0f;
  self->fb_out = 0.0f;
  self->delta_out = 0.0f;
  self->initialized = false;
}

static void _set_limits(ctrl_base_t *this, float out_min, float out_max) {
  pid_dev_t *self = (pid_dev_t *)this;

  self->cfg.out_min = out_min;
  self->cfg.out_max = out_max;
  self->base.out = _clampf(self->base.out, out_min, out_max);
}

static void _set_dt(ctrl_base_t *this, float dt) {
  if (dt <= 0.0f) {
    return;
  }
  pid_dev_t *self = (pid_dev_t *)this;
  self->cfg.dt = dt;
}

static void _set_gains(pid_dev_t *this, float kp, float ki, float kd) {
  this->cfg.kp = kp;
  this->cfg.ki = ki;
  this->cfg.kd = kd;
  if (ki == 0.0f && this->cfg.mode == PID_MODE_POSITION) {
    this->i_out = 0.0f;
  }
  if (kd == 0.0f) {
    this->d_out = 0.0f;
  }
}

static const ctrl_base_ops_t _base_ops = {
  .update = _update,
  .update_ff = _update_ff,
  .reset = _reset,
  .set_limits = _set_limits,
  .set_dt = _set_dt,
};

static const pid_dev_ops_t _pid_ops = {
  .set_gains = _set_gains,
};

HAL_StatusTypeDef Dev_PID_Init(pid_dev_t *this, const char *name, const pid_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->dt <= 0.0f) {
    return HAL_ERROR;
  }

  Dev_Ctrl_Base_Init(&this->base, name, &_base_ops);
  this->cfg = *cfg;
  this->ops = &_pid_ops;
  _reset(&this->base);

  return HAL_OK;
}
