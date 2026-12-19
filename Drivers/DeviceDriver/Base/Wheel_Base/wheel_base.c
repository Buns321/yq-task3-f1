#include "wheel_base.h"

static inline wheel_base_t *_ctrl_owner(wheel_ctrl_t *this) {
  return (wheel_base_t *)((uint8_t *)this - offsetof(wheel_base_t, ctrl));
}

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

static float _calc_feedforward(wheel_ctrl_t *this, float v_ref_cnts) {
  const wheel_ctrl_cfg_t *cfg = &this->cfg;

  /* 1. 静摩擦死区前馈 d (零速附近线性斜坡过渡防定点抖动) */
  float ff_friction = 0.0f;
  if (cfg->deadzone_ff_duty > 0.0f) {
    if (cfg->ff_ramp_speed_cnts > 0.0f) {
      float scale = _clampf(v_ref_cnts / cfg->ff_ramp_speed_cnts, -1.0f, 1.0f);
      ff_friction = cfg->deadzone_ff_duty * scale;
    } else if (v_ref_cnts > 0.0f) {
      ff_friction = cfg->deadzone_ff_duty;
    } else if (v_ref_cnts < 0.0f) {
      ff_friction = -cfg->deadzone_ff_duty;
    }
  }

  /* 2. 速度黏滞前馈 C * v_ref_cnts */
  float ff_vel = (cfg->vel_ff_duty_per_cnts > 0.0f) ? (cfg->vel_ff_duty_per_cnts * v_ref_cnts) : 0.0f;

  /* 3. 加速度惯量前馈 M * (v_ref_cnts[k] - v_ref_cnts[k-1]) / dt_s (首拍对齐防启动尖峰) */
  float ff_acc = 0.0f;
  if (!this->ff_initialized) {
    this->prev_v_ref_cnts = v_ref_cnts;
    this->ff_initialized = true;
  } else if (cfg->acc_ff_duty_per_cnts2 > 0.0f && cfg->dt_ms > 0.0f) {
    float dt_s = cfg->dt_ms * DEV_MS_TO_S;
    ff_acc = cfg->acc_ff_duty_per_cnts2 * (v_ref_cnts - this->prev_v_ref_cnts) / dt_s;
    if (cfg->acc_ff_limit_duty > 0.0f) {
      ff_acc = _clampf(ff_acc, -cfg->acc_ff_limit_duty, cfg->acc_ff_limit_duty);
    }
  }
  this->prev_v_ref_cnts = v_ref_cnts;

  return ff_friction + ff_vel + ff_acc;
}

static void _ctrl_reset(wheel_ctrl_t *this) {
  wheel_base_t *w = _ctrl_owner(this);

  if (this->vel_ctrl != NULL && this->vel_ctrl->ops->reset != NULL) {
    this->vel_ctrl->ops->reset(this->vel_ctrl);
  }
  if (this->pos_ctrl != NULL && this->pos_ctrl->ops->reset != NULL) {
    this->pos_ctrl->ops->reset(this->pos_ctrl);
  }
  if (w->ops != NULL && w->ops->reset_speed_filter != NULL) {
    w->ops->reset_speed_filter(w);
  }

  float cur_cnt = (w->ops != NULL && w->ops->get_total_cnt != NULL)
                  ? (float)w->ops->get_total_cnt(w) : 0.0f;
  float cur_deg = (w->ops != NULL && w->ops->get_angle_deg != NULL)
                  ? w->ops->get_angle_deg(w) : 0.0f;

  this->target_speed_cnts = 0.0f;
  this->target_speed_smooth_cnts = 0.0f;
  this->target_deg = cur_deg;
  this->target_deg_smooth = cur_deg;
  this->prev_v_ref_cnts = 0.0f;
  this->ff_initialized = false;
  this->prev_target_cnt = cur_cnt;
  this->pos_ff_initialized = false;

  this->v_ref_cnts = 0.0f;
  this->actual_v_cnts = 0.0f;
  this->actual_cnt = cur_cnt;
  this->actual_deg = cur_deg;
  this->angle_err_deg = 0.0f;
  this->pos_ff_out = 0.0f;
  this->ff_out = 0.0f;
  this->duty_out = 0.0f;
}

static void _ctrl_step(wheel_ctrl_t *this) {
  wheel_base_t *w = _ctrl_owner(this);
  if (w->ops == NULL) {
    return;
  }

  /* 1. 显式触发一次编码器采样并读取状态 */
  w->ops->update(w);

  float actual_v_cnts = w->ops->get_speed_filtered_cnts(w);
  float actual_cnt = (float)w->ops->get_total_cnt(w);
  float actual_deg = w->ops->get_angle_deg(w);

  this->actual_v_cnts = actual_v_cnts;
  this->actual_cnt = actual_cnt;
  this->actual_deg = actual_deg;

  if (this->mode == WHEEL_CTRL_MODE_IDLE || this->vel_ctrl == NULL) {
    this->v_ref_cnts = 0.0f;
    this->angle_err_deg = 0.0f;
    this->pos_ff_out = 0.0f;
    this->ff_out = 0.0f;
    this->duty_out = 0.0f;
    w->ops->set_duty_signed(w, 0.0f);
    return;
  }

  float tar_k = this->cfg.tar_filter_k;
  float v_ref_cnts = 0.0f;

  if (this->mode == WHEEL_CTRL_MODE_POSITION && this->pos_ctrl != NULL) {
    /* 2a. 外环：角度目标平滑 -> 换算脉冲 -> 指令速度前馈 + 位置控制器 -> 期望速度 (cnt/s) */
    this->target_deg_smooth += tar_k * (this->target_deg - this->target_deg_smooth);

    float cnt_per_rev = w->ops->get_cnt_per_rev(w);
    float target_cnt = this->target_deg_smooth * (cnt_per_rev / 360.0f);

    float pos_vff = 0.0f;
    if (!this->pos_ff_initialized) {
      this->prev_target_cnt = target_cnt;
      this->pos_ff_initialized = true;
    } else if (this->cfg.pos_vff_k > 0.0f && this->cfg.dt_ms > 0.0f) {
      float dt_s = this->cfg.dt_ms * DEV_MS_TO_S;
      float pos_vff_raw = this->cfg.pos_vff_k * (target_cnt - this->prev_target_cnt) / dt_s;
      if (this->cfg.pos_vff_limit_cnts > 0.0f) {
        pos_vff_raw = _clampf(pos_vff_raw, -this->cfg.pos_vff_limit_cnts, this->cfg.pos_vff_limit_cnts);
      }
      float vff_k = _sanitize_filter_k(this->cfg.pos_vff_filter_k);
      pos_vff = this->pos_ff_out + vff_k * (pos_vff_raw - this->pos_ff_out);
      if (pos_vff_raw == 0.0f && _absf(pos_vff) < 1.0f) {
        pos_vff = 0.0f;
      }
    }
    this->prev_target_cnt = target_cnt;
    this->pos_ff_out = pos_vff;

    if (this->pos_ctrl->ops->update_ff != NULL) {
      v_ref_cnts = this->pos_ctrl->ops->update_ff(this->pos_ctrl, target_cnt, actual_cnt, pos_vff);
    } else {
      v_ref_cnts = this->pos_ctrl->ops->update(this->pos_ctrl, target_cnt, actual_cnt) + pos_vff;
    }
    this->angle_err_deg = this->target_deg_smooth - actual_deg;
  } else {
    /* 2b. 单环速度模式：目标速度平滑 */
    this->target_speed_smooth_cnts += tar_k * (this->target_speed_cnts - this->target_speed_smooth_cnts);
    if (this->target_speed_cnts == 0.0f &&
        this->target_speed_smooth_cnts > -1.0f &&
        this->target_speed_smooth_cnts < 1.0f) {
      this->target_speed_smooth_cnts = 0.0f;
    }
    v_ref_cnts = this->target_speed_smooth_cnts;
    this->angle_err_deg = 0.0f;
    this->pos_ff_out = 0.0f;
  }

  /* 3. 物理前馈补偿 (静摩擦 d + 速度 C*v_ref_cnts + 加速度 M*dv_ref/dt_s) */
  float ff = _calc_feedforward(this, v_ref_cnts);

  /* 4. 内环：速度控制器 -> 输出占空比 [-1, 1] */
  float out;
  if (this->vel_ctrl->ops->update_ff != NULL) {
    out = this->vel_ctrl->ops->update_ff(this->vel_ctrl, v_ref_cnts, actual_v_cnts, ff);
  } else {
    out = this->vel_ctrl->ops->update(this->vel_ctrl, v_ref_cnts, actual_v_cnts) + ff;
  }
  w->ops->set_duty_signed(w, out);

  this->v_ref_cnts = v_ref_cnts;
  this->ff_out = ff;
  this->duty_out = out;
}

static void _ctrl_set_mode(wheel_ctrl_t *this, wheel_ctrl_mode_e mode) {
  wheel_base_t *w = _ctrl_owner(this);

  if (mode == this->mode) {
    return;
  }
  if (mode != WHEEL_CTRL_MODE_IDLE && this->vel_ctrl == NULL) {
    return;
  }
  if (mode == WHEEL_CTRL_MODE_POSITION && this->pos_ctrl == NULL) {
    return;
  }

  wheel_ctrl_mode_e prev_mode = this->mode;
  this->mode = mode;

  if (mode == WHEEL_CTRL_MODE_IDLE) {
    if (this->vel_ctrl != NULL && this->vel_ctrl->ops->reset != NULL) {
      this->vel_ctrl->ops->reset(this->vel_ctrl);
    }
    if (this->pos_ctrl != NULL && this->pos_ctrl->ops->reset != NULL) {
      this->pos_ctrl->ops->reset(this->pos_ctrl);
    }
    this->target_speed_smooth_cnts = 0.0f;
    this->prev_v_ref_cnts = 0.0f;
    this->ff_initialized = false;
    this->prev_target_cnt = 0.0f;
    this->pos_ff_initialized = false;
    this->v_ref_cnts = 0.0f;
    this->angle_err_deg = 0.0f;
    this->pos_ff_out = 0.0f;
    this->ff_out = 0.0f;
    this->duty_out = 0.0f;
    if (w->ops != NULL && w->ops->set_duty_signed != NULL) {
      w->ops->set_duty_signed(w, 0.0f);
    }
    return;
  }

  if (prev_mode == WHEEL_CTRL_MODE_IDLE && this->vel_ctrl->ops->reset != NULL) {
    this->vel_ctrl->ops->reset(this->vel_ctrl);
  }

  if (mode == WHEEL_CTRL_MODE_SPEED) {
    if (this->pos_ctrl != NULL && this->pos_ctrl->ops->reset != NULL) {
      this->pos_ctrl->ops->reset(this->pos_ctrl);
    }
    this->target_speed_smooth_cnts = w->ops->get_speed_filtered_cnts(w);
    this->angle_err_deg = 0.0f;
    this->pos_ff_initialized = false;
    this->pos_ff_out = 0.0f;
  } else if (mode == WHEEL_CTRL_MODE_POSITION) {
    /* 无扰切换：将角度目标与平滑状态同步到当前实际角度 */
    float cur_deg = w->ops->get_angle_deg(w);
    this->actual_deg = cur_deg;
    this->target_deg = cur_deg;
    this->target_deg_smooth = cur_deg;
    this->pos_ff_initialized = false;
    this->pos_ff_out = 0.0f;
    if (this->pos_ctrl->ops->reset != NULL) {
      this->pos_ctrl->ops->reset(this->pos_ctrl);
    }
  }
}

static void _ctrl_set_target_speed_cnts(wheel_ctrl_t *this, float speed_cnts) {
  this->target_speed_cnts = speed_cnts;
}

static void _ctrl_set_target_speed_direct_cnts(wheel_ctrl_t *this, float speed_cnts) {
  this->target_speed_cnts = speed_cnts;
  this->target_speed_smooth_cnts = speed_cnts;
}

static void _ctrl_set_target_deg(wheel_ctrl_t *this, float deg) {
  this->target_deg = deg;
}

static void _ctrl_set_max_speed_cnts(wheel_ctrl_t *this, float max_speed_cnts) {
  if (this->pos_ctrl != NULL && this->pos_ctrl->ops->set_limits != NULL) {
    float limit_cnts = _absf(max_speed_cnts);
    this->pos_ctrl->ops->set_limits(this->pos_ctrl, -limit_cnts, limit_cnts);
  }
}

static void _ctrl_set_tar_filter_k(wheel_ctrl_t *this, float k) {
  this->cfg.tar_filter_k = _sanitize_filter_k(k);
}

static void _ctrl_set_v_filter_k(wheel_ctrl_t *this, float k) {
  wheel_base_t *w = _ctrl_owner(this);
  this->cfg.v_filter_k = _sanitize_filter_k(k);
  if (w->ops != NULL && w->ops->set_speed_filter_k != NULL) {
    w->ops->set_speed_filter_k(w, this->cfg.v_filter_k);
  }
}

static const wheel_ctrl_ops_t _ctrl_ops = {
  .step = _ctrl_step,
  .reset = _ctrl_reset,
  .set_mode = _ctrl_set_mode,
  .set_target_speed_cnts = _ctrl_set_target_speed_cnts,
  .set_target_speed_direct_cnts = _ctrl_set_target_speed_direct_cnts,
  .set_target_deg = _ctrl_set_target_deg,
  .set_max_speed_cnts = _ctrl_set_max_speed_cnts,
  .set_tar_filter_k = _ctrl_set_tar_filter_k,
  .set_v_filter_k = _ctrl_set_v_filter_k,
};

void Dev_Wheel_Base_Init(
  wheel_base_t *this,
  const char *name,
  const wheel_base_ops_t *ops,
  pid_dev_t *vel_ctrl,
  pid_dev_t *pos_ctrl,
  const wheel_ctrl_cfg_t *ctrl_cfg) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->ops = ops;
  this->duty_signed = 0.0f;
  this->enabled = false;
  this->ctrl = (wheel_ctrl_t){0};
  this->ctrl.ops = &_ctrl_ops;
  this->ctrl.mode = WHEEL_CTRL_MODE_IDLE;
  this->ctrl.cfg.tar_filter_k = 1.0f;
  this->ctrl.cfg.v_filter_k = 1.0f;

  if (vel_ctrl != NULL && vel_ctrl->ops != NULL && vel_ctrl->ops->update != NULL && ctrl_cfg != NULL) {
    wheel_ctrl_t *c = &this->ctrl;
    c->vel_ctrl = vel_ctrl;
    if (pos_ctrl != NULL && pos_ctrl->ops != NULL && pos_ctrl->ops->update != NULL) {
      c->pos_ctrl = pos_ctrl;
    }
    c->cfg = *ctrl_cfg;
    c->cfg.pos_vff_filter_k = _sanitize_filter_k(ctrl_cfg->pos_vff_filter_k);
    c->cfg.tar_filter_k = _sanitize_filter_k(ctrl_cfg->tar_filter_k);
    c->cfg.v_filter_k = _sanitize_filter_k(ctrl_cfg->v_filter_k);

    if (this->ops != NULL && this->ops->set_speed_filter_k != NULL) {
      this->ops->set_speed_filter_k(this, c->cfg.v_filter_k);
    }
    _ctrl_reset(c);
  }
}
