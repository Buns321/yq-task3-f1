#include "wheel_base.h"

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

static inline float _sanitize_filter_k(float k) {
  return (k <= 0.0f || k > 1.0f) ? 1.0f : k;
}

static float _calc_feedforward(wheel_ctrl_state_t *s, float v_ref) {
  const wheel_ctrl_cfg_t *cfg = &s->cfg;

  /* 1. 静摩擦死区前馈 d (零速附近线性斜坡过渡防定点抖动) */
  float ff_friction = 0.0f;
  if (cfg->deadzone_ff > 0.0f) {
    if (cfg->ff_ramp_speed > 0.0f) {
      float scale = _clampf(v_ref / cfg->ff_ramp_speed, -1.0f, 1.0f);
      ff_friction = cfg->deadzone_ff * scale;
    } else if (v_ref > 0.0f) {
      ff_friction = cfg->deadzone_ff;
    } else if (v_ref < 0.0f) {
      ff_friction = -cfg->deadzone_ff;
    }
  }

  /* 2. 速度黏滞前馈 C * v_ref */
  float ff_vel = (cfg->vel_ff_k > 0.0f) ? (cfg->vel_ff_k * v_ref) : 0.0f;

  /* 3. 加速度惯量前馈 M * (v_ref[k] - v_ref[k-1]) / dt (首拍对齐防启动尖峰) */
  float ff_acc = 0.0f;
  if (!s->ff_initialized) {
    s->prev_v_ref = v_ref;
    s->ff_initialized = true;
  } else if (cfg->acc_ff_k > 0.0f && cfg->dt > 0.0f) {
    ff_acc = cfg->acc_ff_k * (v_ref - s->prev_v_ref) / cfg->dt;
    if (cfg->acc_ff_limit > 0.0f) {
      ff_acc = _clampf(ff_acc, -cfg->acc_ff_limit, cfg->acc_ff_limit);
    }
  }
  s->prev_v_ref = v_ref;

  return ff_friction + ff_vel + ff_acc;
}

static void _ctrl_reset(wheel_base_t *this) {
  wheel_ctrl_state_t *s = &this->ctrl_state;

  if (s->vel_ctrl != NULL && s->vel_ctrl->ops->reset != NULL) {
    s->vel_ctrl->ops->reset(s->vel_ctrl);
  }
  if (s->pos_ctrl != NULL && s->pos_ctrl->ops->reset != NULL) {
    s->pos_ctrl->ops->reset(s->pos_ctrl);
  }
  if (this->ops != NULL && this->ops->reset_speed_filter != NULL) {
    this->ops->reset_speed_filter(this);
  }

  float cur_cnt = (this->ops != NULL && this->ops->get_total_cnt != NULL)
                  ? (float)this->ops->get_total_cnt(this) : 0.0f;
  float cur_deg = (this->ops != NULL && this->ops->get_angle_deg != NULL)
                  ? this->ops->get_angle_deg(this) : 0.0f;

  s->target_speed = 0.0f;
  s->target_speed_smooth = 0.0f;
  s->target_deg = cur_deg;
  s->target_deg_smooth = cur_deg;
  s->prev_v_ref = 0.0f;
  s->ff_initialized = false;

  s->v_ref = 0.0f;
  s->actual_v = 0.0f;
  s->actual_cnt = cur_cnt;
  s->actual_deg = cur_deg;
  s->angle_err = 0.0f;
  s->ff_out = 0.0f;
  s->power_out = 0.0f;
}

static void _ctrl_step(wheel_base_t *this) {
  wheel_ctrl_state_t *s = &this->ctrl_state;
  if (this->ops == NULL) {
    return;
  }

  /* 1. 显式触发一次编码器采样并读取状态 */
  this->ops->update(this);

  float actual_v = this->ops->get_speed_filtered(this);
  float actual_cnt = (float)this->ops->get_total_cnt(this);
  float actual_deg = this->ops->get_angle_deg(this);

  s->actual_v = actual_v;
  s->actual_cnt = actual_cnt;
  s->actual_deg = actual_deg;

  if (s->mode == WHEEL_CTRL_MODE_IDLE || s->vel_ctrl == NULL) {
    s->v_ref = 0.0f;
    s->angle_err = 0.0f;
    s->ff_out = 0.0f;
    s->power_out = 0.0f;
    this->ops->set_power(this, 0.0f);
    return;
  }

  float tar_k = s->cfg.tar_filter_k;
  float v_ref = 0.0f;

  if (s->mode == WHEEL_CTRL_MODE_POSITION && s->pos_ctrl != NULL) {
    /* 2a. 外环：角度目标平滑 -> 换算脉冲 -> 位置控制器输出期望速度 (cnt/s) */
    s->target_deg_smooth += tar_k * (s->target_deg - s->target_deg_smooth);

    float cnt_per_rev = this->ops->get_cnt_per_rev(this);
    float target_cnt = s->target_deg_smooth * (cnt_per_rev / 360.0f);

    v_ref = s->pos_ctrl->ops->update(s->pos_ctrl, target_cnt, actual_cnt);
    s->angle_err = s->target_deg_smooth - actual_deg;
  } else {
    /* 2b. 单环速度模式：目标速度平滑 */
    s->target_speed_smooth += tar_k * (s->target_speed - s->target_speed_smooth);
    if (s->target_speed == 0.0f &&
        s->target_speed_smooth > -1.0f &&
        s->target_speed_smooth < 1.0f) {
      s->target_speed_smooth = 0.0f;
    }
    v_ref = s->target_speed_smooth;
    s->angle_err = 0.0f;
  }

  /* 3. 物理前馈补偿 (静摩擦 d + 速度 C*v_ref + 加速度 M*dv_ref/dt) */
  float ff = _calc_feedforward(s, v_ref);

  /* 4. 内环：速度控制器 -> 输出占空比 [-1, 1] */
  float out;
  if (s->vel_ctrl->ops->update_ff != NULL) {
    out = s->vel_ctrl->ops->update_ff(s->vel_ctrl, v_ref, actual_v, ff);
  } else {
    out = s->vel_ctrl->ops->update(s->vel_ctrl, v_ref, actual_v) + ff;
  }
  this->ops->set_power(this, out);

  s->v_ref = v_ref;
  s->ff_out = ff;
  s->power_out = out;
}

static void _ctrl_set_mode(wheel_base_t *this, wheel_ctrl_mode_e mode) {
  wheel_ctrl_state_t *s = &this->ctrl_state;

  if (mode == s->mode) {
    return;
  }
  if (mode != WHEEL_CTRL_MODE_IDLE && s->vel_ctrl == NULL) {
    return;
  }
  if (mode == WHEEL_CTRL_MODE_POSITION && s->pos_ctrl == NULL) {
    return;
  }

  wheel_ctrl_mode_e prev_mode = s->mode;
  s->mode = mode;

  if (mode == WHEEL_CTRL_MODE_IDLE) {
    if (s->vel_ctrl != NULL && s->vel_ctrl->ops->reset != NULL) {
      s->vel_ctrl->ops->reset(s->vel_ctrl);
    }
    if (s->pos_ctrl != NULL && s->pos_ctrl->ops->reset != NULL) {
      s->pos_ctrl->ops->reset(s->pos_ctrl);
    }
    s->target_speed_smooth = 0.0f;
    s->prev_v_ref = 0.0f;
    s->ff_initialized = false;
    s->v_ref = 0.0f;
    s->angle_err = 0.0f;
    s->ff_out = 0.0f;
    s->power_out = 0.0f;
    if (this->ops != NULL && this->ops->set_power != NULL) {
      this->ops->set_power(this, 0.0f);
    }
    return;
  }

  if (prev_mode == WHEEL_CTRL_MODE_IDLE && s->vel_ctrl->ops->reset != NULL) {
    s->vel_ctrl->ops->reset(s->vel_ctrl);
  }

  if (mode == WHEEL_CTRL_MODE_SPEED) {
    if (s->pos_ctrl != NULL && s->pos_ctrl->ops->reset != NULL) {
      s->pos_ctrl->ops->reset(s->pos_ctrl);
    }
    s->target_speed_smooth = this->ops->get_speed_filtered(this);
    s->angle_err = 0.0f;
  } else if (mode == WHEEL_CTRL_MODE_POSITION) {
    /* 无扰切换：将角度目标与平滑状态同步到当前实际角度 */
    float cur_deg = this->ops->get_angle_deg(this);
    s->actual_deg = cur_deg;
    s->target_deg = cur_deg;
    s->target_deg_smooth = cur_deg;
    if (s->pos_ctrl->ops->reset != NULL) {
      s->pos_ctrl->ops->reset(s->pos_ctrl);
    }
  }
}

static void _ctrl_set_target_speed(wheel_base_t *this, float speed_cnts) {
  this->ctrl_state.target_speed = speed_cnts;
}

static void _ctrl_set_target_speed_direct(wheel_base_t *this, float speed_cnts) {
  this->ctrl_state.target_speed = speed_cnts;
  this->ctrl_state.target_speed_smooth = speed_cnts;
}

static void _ctrl_set_target_deg(wheel_base_t *this, float deg) {
  this->ctrl_state.target_deg = deg;
}

static void _ctrl_set_max_speed(wheel_base_t *this, float max_speed_cnts) {
  wheel_ctrl_state_t *s = &this->ctrl_state;
  if (s->pos_ctrl != NULL && s->pos_ctrl->ops->set_limits != NULL) {
    float v_max = _absf(max_speed_cnts);
    s->pos_ctrl->ops->set_limits(s->pos_ctrl, -v_max, v_max);
  }
}

static void _ctrl_set_tar_filter_k(wheel_base_t *this, float k) {
  this->ctrl_state.cfg.tar_filter_k = _sanitize_filter_k(k);
}

static void _ctrl_set_v_filter_k(wheel_base_t *this, float k) {
  this->ctrl_state.cfg.v_filter_k = _sanitize_filter_k(k);
  if (this->ops != NULL && this->ops->set_speed_filter_k != NULL) {
    this->ops->set_speed_filter_k(this, this->ctrl_state.cfg.v_filter_k);
  }
}

static const wheel_ctrl_ops_t _ctrl_ops = {
  .step = _ctrl_step,
  .reset = _ctrl_reset,
  .set_mode = _ctrl_set_mode,
  .set_target_speed = _ctrl_set_target_speed,
  .set_target_speed_direct = _ctrl_set_target_speed_direct,
  .set_target_deg = _ctrl_set_target_deg,
  .set_max_speed = _ctrl_set_max_speed,
  .set_tar_filter_k = _ctrl_set_tar_filter_k,
  .set_v_filter_k = _ctrl_set_v_filter_k,
};

void Dev_Ctrl_Base_Init(ctrl_base_t *this, const char *name, const ctrl_base_ops_t *ops) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->ops = ops;
  this->target = 0.0f;
  this->measure = 0.0f;
  this->err = 0.0f;
  this->out = 0.0f;
}

void Dev_Wheel_Base_Init(
  wheel_base_t *this,
  const char *name,
  const wheel_base_ops_t *ops,
  ctrl_base_t *vel_ctrl,
  ctrl_base_t *pos_ctrl,
  const wheel_ctrl_cfg_t *ctrl_cfg) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->ops = ops;
  this->ctrl = &_ctrl_ops;
  this->power = 0.0f;
  this->enabled = false;
  this->ctrl_state = (wheel_ctrl_state_t){0};
  this->ctrl_state.mode = WHEEL_CTRL_MODE_IDLE;
  this->ctrl_state.cfg.tar_filter_k = 1.0f;
  this->ctrl_state.cfg.v_filter_k = 1.0f;

  if (vel_ctrl != NULL && vel_ctrl->ops != NULL && vel_ctrl->ops->update != NULL && ctrl_cfg != NULL) {
    wheel_ctrl_state_t *s = &this->ctrl_state;
    s->vel_ctrl = vel_ctrl;
    if (pos_ctrl != NULL && pos_ctrl->ops != NULL && pos_ctrl->ops->update != NULL) {
      s->pos_ctrl = pos_ctrl;
    }
    s->cfg = *ctrl_cfg;
    s->cfg.tar_filter_k = _sanitize_filter_k(ctrl_cfg->tar_filter_k);
    s->cfg.v_filter_k = _sanitize_filter_k(ctrl_cfg->v_filter_k);

    if (this->ops != NULL && this->ops->set_speed_filter_k != NULL) {
      this->ops->set_speed_filter_k(this, s->cfg.v_filter_k);
    }
    _ctrl_reset(this);
  }
}
