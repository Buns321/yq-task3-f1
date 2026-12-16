#include "wheel_tb6612.h"

static void _write_dir(const wheel_tb6612_t *self, GPIO_PinState in1, GPIO_PinState in2) {
  HAL_GPIO_WritePin(self->pins.in1_port, self->pins.in1_pin, in1);
  HAL_GPIO_WritePin(self->pins.in2_port, self->pins.in2_pin, in2);
}

static void _update(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->henc->ops->update(self->henc);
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
    self->hpwm->ops->set_duty(self->hpwm, power);
  } else if (power < 0.0f) {
    _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_SET);
    self->hpwm->ops->set_duty(self->hpwm, -power);
  } else {
    _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_RESET);
    self->hpwm->ops->set_duty(self->hpwm, 0.0f);
  }
}

static void _brake(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  this->power = 0.0f;
  self->hpwm->ops->set_duty(self->hpwm, 0.0f);
  _write_dir(self, GPIO_PIN_SET, GPIO_PIN_SET);
}

static void _coast(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  this->power = 0.0f;
  _write_dir(self, GPIO_PIN_RESET, GPIO_PIN_RESET);
  self->hpwm->ops->set_duty(self->hpwm, 0.0f);
}

static void _enable(wheel_base_t *this, bool enable) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  HAL_GPIO_WritePin(self->pins.stby_port, self->pins.stby_pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
  this->enabled = enable;
}

static float _get_power(wheel_base_t *this) {
  return this->power;
}

static uint32_t _get_counter(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->henc->ops->get_counter(self->henc);
}

static int32_t _get_speed(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->henc->ops->get_speed(self->henc);
}

static float _get_speed_filtered(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->henc->ops->get_speed_filtered(self->henc);
}

static int32_t _get_total_cnt(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->henc->ops->get_total_cnt(self->henc);
}

static float _get_angle_deg(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->henc->ops->get_angle_deg(self->henc);
}

static float _get_cnt_per_rev(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  return self->henc->ops->get_cnt_per_rev(self->henc);
}

static void _set_speed_filter_k(wheel_base_t *this, float k) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->henc->ops->set_speed_filter_k(self->henc, k);
}

static void _reset_total_cnt(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->henc->ops->reset_total_cnt(self->henc);
}

static void _reset_speed_filter(wheel_base_t *this) {
  wheel_tb6612_t *self = (wheel_tb6612_t *)this;
  self->henc->ops->reset_filter(self->henc);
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
  pwm_dev_t *hpwm,
  encoder_dev_t *henc,
  const wheel_tb6612_pins_t *pins,
  ctrl_base_t *vel_ctrl,
  ctrl_base_t *pos_ctrl,
  const wheel_ctrl_cfg_t *ctrl_cfg) {
  if (this == NULL || hpwm == NULL || henc == NULL || pins == NULL ||
      pins->in1_port == NULL || pins->in2_port == NULL) {
    return HAL_ERROR;
  }
  if (vel_ctrl != NULL && (vel_ctrl->ops == NULL || vel_ctrl->ops->update == NULL || ctrl_cfg == NULL)) {
    return HAL_ERROR;
  }
  if (pos_ctrl != NULL && (pos_ctrl->ops == NULL || pos_ctrl->ops->update == NULL)) {
    return HAL_ERROR;
  }

  this->hpwm = hpwm;
  this->henc = henc;
  this->pins = *pins;

  Base_Wheel_Init(&this->base, name, &ops, vel_ctrl, pos_ctrl, ctrl_cfg);

  _coast(&this->base);
  _enable(&this->base, true);
  return HAL_OK;
}
