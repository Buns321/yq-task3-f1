#include "ctrl_pid.h"
#include "wheel_base.h"
#include <math.h>
#include <stddef.h>

static const ctrl_pid_ops_t _ctrl_pid_ops;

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

static float _calc_feedforward(ctrl_pid_t *this, float v_ref_cnts) {
  if (!this->cfg.ff_enabled) {
    this->ff_initialized = false;
    return 0.0f;
  }

  /* 1. 静摩擦死区前馈 d (零速附近线性斜坡过渡防定点抖动) */
  float ff_friction = 0.0f;
  if (this->cfg.deadzone_ff_duty > 0.0f) {
    if (this->cfg.ff_ramp_speed_cnts > 0.0f) {
      float scale = _clampf(v_ref_cnts / this->cfg.ff_ramp_speed_cnts, -1.0f, 1.0f);
      ff_friction = this->cfg.deadzone_ff_duty * scale;
    } else if (v_ref_cnts > 0.0f) {
      ff_friction = this->cfg.deadzone_ff_duty;
    } else if (v_ref_cnts < 0.0f) {
      ff_friction = -this->cfg.deadzone_ff_duty;
    }
  }

  /* 2. 速度黏滞前馈 C * v_ref_cnts */
  float ff_vel = (this->cfg.vel_ff_duty_per_cnts > 0.0f)
                 ? (this->cfg.vel_ff_duty_per_cnts * v_ref_cnts) : 0.0f;

  /* 3. 加速度惯量前馈 M * (v_ref_cnts[k] - v_ref_cnts[k-1]) / dt_s (加减速双向启用；首拍对齐防启动尖峰) */
  float ff_acc = 0.0f;
  if (!this->ff_initialized) {
    this->prev_v_ref_cnts = v_ref_cnts;
    this->ff_initialized = true;
  } else if (this->cfg.acc_ff_duty_per_cnts2 > 0.0f &&
             this->cfg.dt_ms > 0.0f) {
    float dt_s = this->cfg.dt_ms * DEV_MS_TO_S;
    ff_acc = this->cfg.acc_ff_duty_per_cnts2 * (v_ref_cnts - this->prev_v_ref_cnts) / dt_s;
    if (this->cfg.acc_ff_limit_duty > 0.0f) {
      ff_acc = _clampf(ff_acc, -this->cfg.acc_ff_limit_duty, this->cfg.acc_ff_limit_duty);
    }
  }
  this->prev_v_ref_cnts = v_ref_cnts;

  return ff_friction + ff_vel + ff_acc;
}

static void _pid_reset(ctrl_base_t *this) {
  if (((ctrl_pid_t *)this)->has_vel_ctrl &&
      ((ctrl_pid_t *)this)->vel_ctrl.ops != NULL &&
      ((ctrl_pid_t *)this)->vel_ctrl.ops->reset != NULL) {
    ((ctrl_pid_t *)this)->vel_ctrl.ops->reset(&((ctrl_pid_t *)this)->vel_ctrl);
  }
  if (((ctrl_pid_t *)this)->has_pos_ctrl &&
      ((ctrl_pid_t *)this)->pos_ctrl.ops != NULL &&
      ((ctrl_pid_t *)this)->pos_ctrl.ops->reset != NULL) {
    ((ctrl_pid_t *)this)->pos_ctrl.ops->reset(&((ctrl_pid_t *)this)->pos_ctrl);
  }
  if (this->hw != NULL && this->hw->ops != NULL && this->hw->ops->reset_speed_filter != NULL) {
    this->hw->ops->reset_speed_filter(this->hw);
  }

  float cur_cnt = (this->hw != NULL && this->hw->ops != NULL && this->hw->ops->get_total_cnt != NULL)
                  ? (float)this->hw->ops->get_total_cnt(this->hw) : 0.0f;
  float cur_deg = (this->hw != NULL && this->hw->ops != NULL && this->hw->ops->get_angle_deg != NULL)
                  ? this->hw->ops->get_angle_deg(this->hw) : 0.0f;

  this->target_speed_cnts = 0.0f;
  ((ctrl_pid_t *)this)->target_speed_smooth_cnts = 0.0f;
  this->target_deg = cur_deg;
  this->target_deg_smooth = cur_deg;
  ((ctrl_pid_t *)this)->prev_v_ref_cnts = 0.0f;
  ((ctrl_pid_t *)this)->ff_initialized = false;
  ((ctrl_pid_t *)this)->prev_target_cnt = cur_cnt;
  ((ctrl_pid_t *)this)->pos_ff_initialized = false;

  this->vel_err_cnts = 0.0f;
  this->v_ref_cnts = 0.0f;
  this->actual_v_cnts = 0.0f;
  this->actual_cnt = cur_cnt;
  this->actual_deg = cur_deg;
  this->angle_err_deg = 0.0f;
  ((ctrl_pid_t *)this)->pos_ff_out = 0.0f;
  this->duty_out = 0.0f;
}

static void _pid_step(ctrl_base_t *this) {
  if (this->hw == NULL || this->hw->ops == NULL) {
    return;
  }

  /* 1. 显式触发一次编码器采样并读取状态 */
  this->ops->sample(this);

  if (this->mode == WHEEL_CTRL_MODE_IDLE || !((ctrl_pid_t *)this)->has_vel_ctrl) {
    this->vel_err_cnts = 0.0f;
    this->v_ref_cnts = 0.0f;
    this->angle_err_deg = 0.0f;
    ((ctrl_pid_t *)this)->pos_ff_out = 0.0f;
    this->duty_out = 0.0f;
    if (this->hw->ops->coast != NULL) {
      this->hw->ops->coast(this->hw);
    } else if (this->hw->ops->set_duty_signed != NULL) {
      this->hw->ops->set_duty_signed(this->hw, 0.0f);
    }
    return;
  }

  float tar_k = ((ctrl_pid_t *)this)->cfg.tar_filter_k;
  float v_ref_cnts = 0.0f;

  if (this->mode == WHEEL_CTRL_MODE_POSITION && ((ctrl_pid_t *)this)->has_pos_ctrl) {
    /* 2a. 外环：角度目标平滑 -> 换算脉冲 -> 指令速度前馈 + 位置控制器 -> 期望速度 (cnt/s) */
    this->target_deg_smooth +=
        tar_k * (this->target_deg - this->target_deg_smooth);

    float cnt_per_rev = this->hw->ops->get_cnt_per_rev(this->hw);
    float target_cnt = this->target_deg_smooth * (cnt_per_rev / 360.0f);

    float pos_vff = 0.0f;
    if (!((ctrl_pid_t *)this)->cfg.ff_enabled) {
      ((ctrl_pid_t *)this)->pos_ff_initialized = false;
    } else if (!((ctrl_pid_t *)this)->pos_ff_initialized) {
      ((ctrl_pid_t *)this)->prev_target_cnt = target_cnt;
      ((ctrl_pid_t *)this)->pos_ff_initialized = true;
    } else if (((ctrl_pid_t *)this)->cfg.pos_vff_k > 0.0f &&
               ((ctrl_pid_t *)this)->cfg.dt_ms > 0.0f) {
      float dt_s = ((ctrl_pid_t *)this)->cfg.dt_ms * DEV_MS_TO_S;
      float pos_vff_raw =
          ((ctrl_pid_t *)this)->cfg.pos_vff_k *
          (target_cnt - ((ctrl_pid_t *)this)->prev_target_cnt) / dt_s;
      if (((ctrl_pid_t *)this)->cfg.pos_vff_limit_cnts > 0.0f) {
        pos_vff_raw = _clampf(pos_vff_raw,
                              -((ctrl_pid_t *)this)->cfg.pos_vff_limit_cnts,
                              ((ctrl_pid_t *)this)->cfg.pos_vff_limit_cnts);
      }
      float vff_k = _sanitize_filter_k(((ctrl_pid_t *)this)->cfg.pos_vff_filter_k);
      pos_vff = ((ctrl_pid_t *)this)->pos_ff_out +
                vff_k * (pos_vff_raw - ((ctrl_pid_t *)this)->pos_ff_out);
      if (pos_vff_raw == 0.0f && _absf(pos_vff) < 1.0f) {
        pos_vff = 0.0f;
      }
    }
    ((ctrl_pid_t *)this)->prev_target_cnt = target_cnt;
    ((ctrl_pid_t *)this)->pos_ff_out = pos_vff;

    v_ref_cnts = ((ctrl_pid_t *)this)->pos_ctrl.ops->update_ff(
        &((ctrl_pid_t *)this)->pos_ctrl, target_cnt, this->actual_cnt, pos_vff);
    this->angle_err_deg = this->target_deg_smooth - this->actual_deg;
  } else {
    /* 2b. 单环速度模式：目标速度平滑 */
    ((ctrl_pid_t *)this)->target_speed_smooth_cnts +=
        tar_k * (this->target_speed_cnts - ((ctrl_pid_t *)this)->target_speed_smooth_cnts);
    if (this->target_speed_cnts == 0.0f &&
        ((ctrl_pid_t *)this)->target_speed_smooth_cnts > -1.0f &&
        ((ctrl_pid_t *)this)->target_speed_smooth_cnts < 1.0f) {
      ((ctrl_pid_t *)this)->target_speed_smooth_cnts = 0.0f;
    }
    v_ref_cnts = ((ctrl_pid_t *)this)->target_speed_smooth_cnts;
    this->angle_err_deg = 0.0f;
    ((ctrl_pid_t *)this)->pos_ff_out = 0.0f;
  }

  /* 3. 物理前馈补偿 (静摩擦 d + 速度 C*v_ref_cnts + 加速度 M*dv_ref/dt_s) */
  float ff = _calc_feedforward((ctrl_pid_t *)this, v_ref_cnts);

  /* 4. 内环：速度控制器 -> 输出占空比 [-1, 1] */
  float out = ((ctrl_pid_t *)this)->vel_ctrl.ops->update_ff(
      &((ctrl_pid_t *)this)->vel_ctrl, v_ref_cnts, this->actual_v_cnts, ff);
  this->vel_err_cnts = ((ctrl_pid_t *)this)->vel_ctrl.err;
  this->hw->ops->set_duty_signed(this->hw, out);

  this->v_ref_cnts = v_ref_cnts;
  this->duty_out = out;
}

static void _pid_set_mode(ctrl_base_t *this, wheel_ctrl_mode_e mode) {
  if (mode == this->mode) {
    return;
  }
  if (mode != WHEEL_CTRL_MODE_IDLE && !((ctrl_pid_t *)this)->has_vel_ctrl) {
    return;
  }
  if (mode == WHEEL_CTRL_MODE_POSITION && !((ctrl_pid_t *)this)->has_pos_ctrl) {
    return;
  }

  wheel_ctrl_mode_e prev_mode = this->mode;
  this->mode = mode;

  if (mode == WHEEL_CTRL_MODE_IDLE) {
    if (((ctrl_pid_t *)this)->has_vel_ctrl &&
        ((ctrl_pid_t *)this)->vel_ctrl.ops != NULL &&
        ((ctrl_pid_t *)this)->vel_ctrl.ops->reset != NULL) {
      ((ctrl_pid_t *)this)->vel_ctrl.ops->reset(&((ctrl_pid_t *)this)->vel_ctrl);
    }
    if (((ctrl_pid_t *)this)->has_pos_ctrl &&
        ((ctrl_pid_t *)this)->pos_ctrl.ops != NULL &&
        ((ctrl_pid_t *)this)->pos_ctrl.ops->reset != NULL) {
      ((ctrl_pid_t *)this)->pos_ctrl.ops->reset(&((ctrl_pid_t *)this)->pos_ctrl);
    }
    ((ctrl_pid_t *)this)->target_speed_smooth_cnts = 0.0f;
    ((ctrl_pid_t *)this)->prev_v_ref_cnts = 0.0f;
    ((ctrl_pid_t *)this)->ff_initialized = false;
    ((ctrl_pid_t *)this)->prev_target_cnt = 0.0f;
    ((ctrl_pid_t *)this)->pos_ff_initialized = false;
    this->vel_err_cnts = 0.0f;
    this->v_ref_cnts = 0.0f;
    this->angle_err_deg = 0.0f;
    ((ctrl_pid_t *)this)->pos_ff_out = 0.0f;
    this->duty_out = 0.0f;
    if (this->hw != NULL && this->hw->ops != NULL) {
      if (this->hw->ops->coast != NULL) {
        this->hw->ops->coast(this->hw);
      } else if (this->hw->ops->set_duty_signed != NULL) {
        this->hw->ops->set_duty_signed(this->hw, 0.0f);
      }
    }
    return;
  }

  if (prev_mode == WHEEL_CTRL_MODE_IDLE &&
      ((ctrl_pid_t *)this)->vel_ctrl.ops != NULL &&
      ((ctrl_pid_t *)this)->vel_ctrl.ops->reset != NULL) {
    ((ctrl_pid_t *)this)->vel_ctrl.ops->reset(&((ctrl_pid_t *)this)->vel_ctrl);
  }

  if (mode == WHEEL_CTRL_MODE_SPEED) {
    if (((ctrl_pid_t *)this)->has_pos_ctrl &&
        ((ctrl_pid_t *)this)->pos_ctrl.ops != NULL &&
        ((ctrl_pid_t *)this)->pos_ctrl.ops->reset != NULL) {
      ((ctrl_pid_t *)this)->pos_ctrl.ops->reset(&((ctrl_pid_t *)this)->pos_ctrl);
    }
    ((ctrl_pid_t *)this)->target_speed_smooth_cnts =
        (this->hw != NULL && this->hw->ops != NULL &&
         this->hw->ops->get_speed_filtered_cnts != NULL)
        ? this->hw->ops->get_speed_filtered_cnts(this->hw) : 0.0f;
    this->angle_err_deg = 0.0f;
    ((ctrl_pid_t *)this)->pos_ff_initialized = false;
    ((ctrl_pid_t *)this)->pos_ff_out = 0.0f;
  } else if (mode == WHEEL_CTRL_MODE_POSITION) {
    /* 无扰切换：将角度目标与平滑状态同步到当前实际角度 */
    float cur_deg = (this->hw != NULL && this->hw->ops != NULL &&
                     this->hw->ops->get_angle_deg != NULL)
                    ? this->hw->ops->get_angle_deg(this->hw) : 0.0f;
    this->actual_deg = cur_deg;
    this->target_deg = cur_deg;
    this->target_deg_smooth = cur_deg;
    ((ctrl_pid_t *)this)->pos_ff_initialized = false;
    ((ctrl_pid_t *)this)->pos_ff_out = 0.0f;
    if (((ctrl_pid_t *)this)->pos_ctrl.ops != NULL &&
        ((ctrl_pid_t *)this)->pos_ctrl.ops->reset != NULL) {
      ((ctrl_pid_t *)this)->pos_ctrl.ops->reset(&((ctrl_pid_t *)this)->pos_ctrl);
    }
  }
}

static void _pid_set_target_speed_cnts(ctrl_base_t *this, float speed_cnts) {
  this->target_speed_cnts = speed_cnts;
}

static void _pid_set_target_speed_direct_cnts(ctrl_base_t *this, float speed_cnts) {
  this->target_speed_cnts = speed_cnts;
  ((ctrl_pid_t *)this)->target_speed_smooth_cnts = speed_cnts;
}

static void _pid_set_target_deg(ctrl_base_t *this, float deg) {
  this->target_deg = deg;
}

static void _pid_set_max_speed_cnts(ctrl_base_t *this, float max_speed_cnts) {
  if (((ctrl_pid_t *)this)->has_pos_ctrl &&
      ((ctrl_pid_t *)this)->pos_ctrl.ops != NULL &&
      ((ctrl_pid_t *)this)->pos_ctrl.ops->set_limits != NULL) {
    float limit_cnts = _absf(max_speed_cnts);
    ((ctrl_pid_t *)this)->pos_ctrl.ops->set_limits(
        &((ctrl_pid_t *)this)->pos_ctrl, -limit_cnts, limit_cnts);
  }
}

static const ctrl_base_ops_t _pid_ctrl_ops = {
  .step = _pid_step,
  .reset = _pid_reset,
  .set_mode = _pid_set_mode,
  .set_target_speed_cnts = _pid_set_target_speed_cnts,
  .set_target_speed_direct_cnts = _pid_set_target_speed_direct_cnts,
  .set_target_deg = _pid_set_target_deg,
  .set_max_speed_cnts = _pid_set_max_speed_cnts,
  .sample = Ctrl_Base_Sample,
  .set_v_filter_k = Ctrl_Base_SetVFilterK,
};

static HAL_StatusTypeDef _apply_cfg(
  ctrl_pid_t *this,
  const pid_cfg_t *vel_pid_cfg,
  const pid_cfg_t *pos_pid_cfg,
  const wheel_ctrl_cfg_t *ctrl_cfg) {
  if (this == NULL || vel_pid_cfg == NULL || ctrl_cfg == NULL) {
    return HAL_ERROR;
  }

  HAL_StatusTypeDef status = Dev_PID_Init(&this->vel_ctrl, "pid_v", vel_pid_cfg);
  if (status != HAL_OK) {
    return status;
  }
  this->has_vel_ctrl = true;

  this->has_pos_ctrl = false;
  if (pos_pid_cfg != NULL) {
    status = Dev_PID_Init(&this->pos_ctrl, "pid_x", pos_pid_cfg);
    if (status != HAL_OK) {
      return status;
    }
    this->has_pos_ctrl = true;
  }

  this->cfg = *ctrl_cfg;
  this->cfg.pos_vff_filter_k = _sanitize_filter_k(ctrl_cfg->pos_vff_filter_k);
  this->cfg.tar_filter_k = _sanitize_filter_k(ctrl_cfg->tar_filter_k);
  return HAL_OK;
}

HAL_StatusTypeDef Dev_Ctrl_PID_Init(
  ctrl_pid_t *this,
  const char *name,
  wheel_base_t *hw,
  const pid_cfg_t *vel_pid_cfg,
  const pid_cfg_t *pos_pid_cfg,
  const wheel_ctrl_cfg_t *ctrl_cfg) {
  if (this == NULL) {
    return HAL_ERROR;
  }

  *this = (ctrl_pid_t){0};
  this->ops = &_ctrl_pid_ops;
  this->cfg.tar_filter_k = 1.0f;

  HAL_StatusTypeDef status = Dev_Ctrl_Base_Init(&this->base, name, &_pid_ctrl_ops, hw);
  if (status != HAL_OK) {
    return status;
  }
  this->base.mode = WHEEL_CTRL_MODE_IDLE;

  if (vel_pid_cfg != NULL && ctrl_cfg != NULL) {
    status = _apply_cfg(this, vel_pid_cfg, pos_pid_cfg, ctrl_cfg);
    if (status != HAL_OK) {
      return status;
    }
    _pid_reset(&this->base);
  }

  return HAL_OK;
}

static void _update_design(ctrl_pid_t *this, const pid_design_t *design, bool force) {
  if (this == NULL || design == NULL) {
    return;
  }

  wheel_ctrl_mode_e cur_mode = this->base.mode;

  if (this->design_inited && !force) {
    bool spec_equal =
        (design->spec.alpha_v_per_s == this->last_spec.alpha_v_per_s) &&
        (design->spec.zeta == this->last_spec.zeta) &&
        (design->spec.t_v_ms == this->last_spec.t_v_ms) &&
        (design->spec.dphi_max_deg == this->last_spec.dphi_max_deg) &&
        (design->spec.du_allow_duty == this->last_spec.du_allow_duty) &&
        (design->spec.t_smooth_ms == this->last_spec.t_smooth_ms) &&
        (design->spec.zero_cancel == this->last_spec.zero_cancel) &&
        (design->spec.vel_ff_scale == this->last_spec.vel_ff_scale) &&
        (design->spec.acc_ff_scale == this->last_spec.acc_ff_scale) &&
        (design->spec.deadzone_ff_scale == this->last_spec.deadzone_ff_scale) &&
        (design->spec.pos_vff_scale == this->last_spec.pos_vff_scale) &&
        (design->spec.acc_ff_limit_duty == this->last_spec.acc_ff_limit_duty) &&
        (design->spec.ff_ramp_ratio == this->last_spec.ff_ramp_ratio);

    if (spec_equal && (!design->spec.zero_cancel || cur_mode == this->last_mode)) {
      return;
    }
  }

  const float ts_s = design->fixed.ts_ms * DEV_MS_TO_S;
  const float tau_s = design->fixed.tau_ms * DEV_MS_TO_S;
  const float td_s = design->fixed.td_ms * DEV_MS_TO_S;

  float m = design->fixed.c_duty_per_cnts * tau_s;
  float kpv = 2.0f * design->spec.zeta * m * design->spec.alpha_v_per_s -
              design->fixed.c_duty_per_cnts;
  if (kpv < 0.0f) {
    kpv = 0.0f;
  }
  float kiv = m * design->spec.alpha_v_per_s * design->spec.alpha_v_per_s;

  bool is_ip = this->has_vel_ctrl && this->vel_ctrl.cfg.p_on_measurement;

  float tv = 0.0f;
  if (design->spec.t_v_ms > 0.0f) {
    tv = design->spec.t_v_ms * DEV_MS_TO_S;
  } else if (is_ip) {
    /* 位置外环下 zero_cancel 不作用于 v_ref，仅 I-P 真正消除了内环零点 */
    tv = (design->spec.alpha_v_per_s > 1e-6f)
         ? (2.0f * design->spec.zeta / design->spec.alpha_v_per_s + td_s) : td_s;
  } else {
    float denom = tau_s * design->spec.alpha_v_per_s * design->spec.alpha_v_per_s;
    tv = (denom > 1e-6f) ? (1.0f / denom + td_s) : td_s;
  }
  float kpx_tv = (tv > 0.001f) ? (1.0f / (4.0f * tv)) : 0.0f;
  float kpx_brk = (m * design->fixed.v_max_cnts > 1e-9f)
                  ? ((design->fixed.u_max_duty +
                      design->fixed.c_duty_per_cnts * design->fixed.v_max_cnts +
                      design->fixed.d_duty) /
                     (m * design->fixed.v_max_cnts))
                  : kpx_tv;
  float kpx = (kpx_tv < kpx_brk) ? kpx_tv : kpx_brk;

  float dphi_deg = (design->spec.dphi_max_deg > 0.0f) ? design->spec.dphi_max_deg : 15.0f;
  if (dphi_deg < 5.0f) dphi_deg = 5.0f;
  if (dphi_deg > 45.0f) dphi_deg = 45.0f;
  float dphi_rad = dphi_deg * 0.0174532925f;
  float kv_lo = 1.0f - expf(-(design->spec.alpha_v_per_s * ts_s) / tanf(dphi_rad));
  float du_allow = (design->spec.du_allow_duty > 0.0f) ? design->spec.du_allow_duty : 0.03f;
  float kv_hi = (kpv * design->fixed.dx_min_cnt > 1e-9f)
                ? ((du_allow * ts_s) /
                   (kpv * design->fixed.dx_min_cnt))
                : 1.0f;
  if (kv_lo < 0.05f) kv_lo = 0.05f;
  if (kv_lo > 1.0f) kv_lo = 1.0f;
  if (kv_hi < 0.05f) kv_hi = 0.05f;
  if (kv_hi > 1.0f) kv_hi = 1.0f;
  float kv = (kv_lo <= kv_hi) ? sqrtf(kv_lo * kv_hi) : (0.5f * (kv_lo + kv_hi));
  if (kv < 0.05f) kv = 0.05f;
  if (kv > 1.0f) kv = 1.0f;

  /* 单速度环零点对消：若开启速度前馈 C*v_ref，闭环分子一次项为 (Kpv + C_ff) */
  float vel_ff_c = (this->cfg.ff_enabled && design->spec.vel_ff_scale > 0.0f)
                   ? (design->spec.vel_ff_scale * design->fixed.c_duty_per_cnts) : 0.0f;
  float zero_num = (is_ip ? 0.0f : kpv) + vel_ff_c;
  float kr = 1.0f;
  if (cur_mode == WHEEL_CTRL_MODE_SPEED && design->spec.zero_cancel && zero_num > 1e-9f) {
    kr = 1.0f - expf(-(kiv / zero_num) * ts_s);
  } else if (design->spec.t_smooth_ms > 0.0f) {
    kr = 1.0f - expf(-3.0f * ts_s / (design->spec.t_smooth_ms * DEV_MS_TO_S));
  }
  if (kr < 0.01f) kr = 0.01f;
  if (kr > 1.0f) kr = 1.0f;

  /* 位置外环速度前馈低通系数：按 5*alpha_v 截止角频率与 Ts 动态换算 */
  float k_pos_vff = 1.0f;
  if (design->spec.alpha_v_per_s > 1e-6f && ts_s > 0.0f) {
    k_pos_vff = 1.0f - expf(-5.0f * design->spec.alpha_v_per_s * ts_s);
  }
  if (k_pos_vff < 0.05f) k_pos_vff = 0.05f;
  if (k_pos_vff > 1.0f) k_pos_vff = 1.0f;

  if (this->has_vel_ctrl && this->vel_ctrl.ops != NULL &&
      this->vel_ctrl.ops->set_gains != NULL) {
    this->vel_ctrl.ops->set_gains(&this->vel_ctrl, kpv, kiv, this->vel_ctrl.cfg.kd);
  }
  if (this->has_pos_ctrl && this->pos_ctrl.ops != NULL &&
      this->pos_ctrl.ops->set_gains != NULL) {
    this->pos_ctrl.ops->set_gains(&this->pos_ctrl, kpx, 0.0f, 0.0f);
  }
  if (this->base.ops != NULL && this->base.ops->set_v_filter_k != NULL) {
    this->base.ops->set_v_filter_k(&this->base, kv);
  }

  /* 统一由物理模型 fixed * 手动缩放系数 spec 派生全部前馈与滤波参数 */
  this->cfg.dt_ms                 = design->fixed.ts_ms;
  this->cfg.vel_ff_duty_per_cnts  = design->spec.vel_ff_scale * design->fixed.c_duty_per_cnts;
  this->cfg.acc_ff_duty_per_cnts2 = design->spec.acc_ff_scale * m;
  this->cfg.acc_ff_limit_duty     = design->spec.acc_ff_limit_duty;
  this->cfg.pos_vff_k             = design->spec.pos_vff_scale;
  this->cfg.pos_vff_limit_cnts    = design->fixed.v_max_cnts;
  this->cfg.pos_vff_filter_k      = _sanitize_filter_k(k_pos_vff);
  this->cfg.deadzone_ff_duty      = design->spec.deadzone_ff_scale * design->fixed.d_duty;
  this->cfg.ff_ramp_speed_cnts    = design->spec.ff_ramp_ratio * design->fixed.v_max_cnts;
  this->cfg.tar_filter_k          = _sanitize_filter_k(kr);

  this->last_spec = design->spec;
  this->last_mode = cur_mode;
  this->design_inited = true;
}

static HAL_StatusTypeDef _load_cfg(
  ctrl_pid_t *this,
  const pid_cfg_t *vel_pid_cfg,
  const pid_cfg_t *pos_pid_cfg,
  const wheel_ctrl_cfg_t *ctrl_cfg) {
  return _apply_cfg(this, vel_pid_cfg, pos_pid_cfg, ctrl_cfg);
}

static const wheel_ctrl_cfg_t *_get_cfg(const ctrl_pid_t *this) {
  return (this != NULL) ? &this->cfg : NULL;
}

static void _set_ff_enabled(ctrl_pid_t *this, bool enabled) {
  if (this == NULL) {
    return;
  }
  if (this->cfg.ff_enabled == enabled) {
    return;
  }
  this->cfg.ff_enabled = enabled;
  this->ff_initialized = false;
  this->pos_ff_initialized = false;
  this->design_inited = false;
  if (!enabled) {
    this->pos_ff_out = 0.0f;
  }
}

static const ctrl_pid_ops_t _ctrl_pid_ops = {
  .update_design = _update_design,
  .load_cfg = _load_cfg,
  .get_cfg = _get_cfg,
  .set_ff_enabled = _set_ff_enabled,
};
