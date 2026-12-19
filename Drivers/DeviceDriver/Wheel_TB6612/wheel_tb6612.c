#include "wheel_tb6612.h"

static void _write_dir(const wheel_tb6612_t *self, GPIO_PinState in1, GPIO_PinState in2) {
  HAL_GPIO_WritePin(self->cfg.pins.in1_port, self->cfg.pins.in1_pin, in1);
  HAL_GPIO_WritePin(self->cfg.pins.in2_port, self->cfg.pins.in2_pin, in2);
}

static void _update(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->cfg.henc->ops->update(self->cfg.henc);
}

static void _set_duty_signed(wheel_base_t *this, float duty_signed) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;

  if (duty_signed > 1.0f) {
    duty_signed = 1.0f;
  } else if (duty_signed < -1.0f) {
    duty_signed = -1.0f;
  }

  this->duty_signed = duty_signed;

  if (duty_signed > 0.0f) {
    _write_dir(self, GPIO_PIN_SET, GPIO_PIN_RESET);
    self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, duty_signed);
  } else if (duty_signed < 0.0f) {
    _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_SET);
    self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, -duty_signed);
  } else {
    _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_RESET);
    self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, 0.0f);
  }
}

static void _brake(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  this->duty_signed = 0.0f;
  self->cfg.hpwm->ops->set_duty(self->cfg.hpwm, 0.0f);
  _write_dir(self, GPIO_PIN_SET, GPIO_PIN_SET);
}

static void _coast(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  this->duty_signed = 0.0f;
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

static float _get_duty_signed(wheel_base_t *this) {
  return this->duty_signed;
}

static uint32_t _get_counter_cnt(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_counter_cnt(self->cfg.henc);
}

static int32_t _get_speed_cnts(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_speed_cnts(self->cfg.henc);
}

static float _get_speed_filtered_cnts(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->cfg.henc->ops->get_speed_filtered_cnts(self->cfg.henc);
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
  .set_duty_signed = _set_duty_signed,
  .brake = _brake,
  .coast = _coast,
  .enable = _enable,
  .get_duty_signed = _get_duty_signed,
  .get_counter_cnt = _get_counter_cnt,
  .get_speed_cnts = _get_speed_cnts,
  .get_speed_filtered_cnts = _get_speed_filtered_cnts,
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
