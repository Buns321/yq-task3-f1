#include "wheel_tb6612.h"

static void _write_dir(const wheel_tb6612_t *self, GPIO_PinState in1, GPIO_PinState in2) {
  HAL_GPIO_WritePin(self->cfg.pins.in1_port, self->cfg.pins.in1_pin, in1);
  HAL_GPIO_WritePin(self->cfg.pins.in2_port, self->cfg.pins.in2_pin, in2);
}

static void _update(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->cfg.henc->ops->update(self->cfg.henc);
}

static void _set_power(wheel_base_t *this, float power) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;

  if (power > 1.0f) {
    power = 1.0f;
  } else if (power < -1.0f) {
    power = -1.0f;
  }

  this->power = power;

  if (power > 0.0f) {
    _write_dir(self, GPIO_PIN_SET, GPIO_PIN_RESET);
    self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, power);
  } else if (power < 0.0f) {
    _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_SET);
    self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, -power);
  } else {
    _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_RESET);
    self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, 0.0f);
  }
}

static void _brake(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  this->power = 0.0f;
  self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, 0.0f);
  _write_dir(self, GPIO_PIN_SET, GPIO_PIN_SET);
}

static void _coast(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  this->power = 0.0f;
  _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_RESET);
  self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, 0.0f);
}

static void _enable(wheel_base_t *this, bool enable) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  if (self->cfg.pins.stby_port != NULL) {
    HAL_GPIO_WritePin(
      self->cfg.pins.stby_port, self->cfg.pins.stby_pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  this->enabled = enable;
}

static float _get_power(wheel_base_t *this) {
  return this->power;
}

static uint32_t _get_counter(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_counter(self->cfg.henc);
}

static int32_t _get_speed(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_speed(self->cfg.henc);
}

static float _get_speed_filtered(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_speed_filtered(self->cfg.henc);
}

static int32_t _get_total_cnt(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_total_cnt(self->cfg.henc);
}

static float _get_angle_deg(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_angle_deg(self->cfg.henc);
}

static float _get_cnt_per_rev(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_cnt_per_rev(self->cfg.henc);
}

static void _set_speed_filter_k(wheel_base_t *this, float k) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->cfg.henc->ops->set_speed_filter_k(self->cfg.henc, k);
}

static void _reset_total_cnt(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->cfg.henc->ops->reset_total_cnt(self->cfg.henc);
}

static void _reset_speed_filter(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->cfg.henc->ops->reset_filter(self->cfg.henc);
}

static const wheel_base_ops_t ops = {
  .update = _update,
  .set_power = _set_power,
  .brake = _brake,
  .coast = _coast,
  .enable = _enable,
  .get_power = _get_power,
  .get_counter = _get_counter,
  .get_speed = _get_speed,
  .get_speed_filtered = _get_speed_filtered,
  .get_total_cnt = _get_total_cnt,
  .get_angle_deg = _get_angle_deg,
  .get_cnt_per_rev = _get_cnt_per_rev,
  .set_speed_filter_k = _set_speed_filter_k,
  .reset_total_cnt = _reset_total_cnt,
  .reset_speed_filter = _reset_speed_filter,
};

HAL_StatusTypeDef Dev_Wheel_TB6612_Init(
  wheel_tb6612_t *this,
  const char *name,
  const wheel_tb6612_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->hpwm == NULL || cfg->henc == NULL ||
      cfg->pins.in1_port == NULL || cfg->pins.in2_port == NULL) {
    return HAL_ERROR;
  }
  if (cfg->vel_ctrl != NULL && (cfg->vel_ctrl->ops == NULL || cfg->vel_ctrl->ops->update == NULL)) {
    return HAL_ERROR;
  }
  if (cfg->pos_ctrl != NULL && (cfg->pos_ctrl->ops == NULL || cfg->pos_ctrl->ops->update == NULL)) {
    return HAL_ERROR;
  }

  this->cfg = *cfg;

  Dev_Wheel_Base_Init(
    &this->base,
    name,
    &ops,
    this->cfg.vel_ctrl,
    this->cfg.pos_ctrl,
    (this->cfg.vel_ctrl != NULL) ? &this->cfg.ctrl_cfg : NULL);

  _coast(&this->base);
  _enable(&this->base, true);
  return HAL_OK;
}
