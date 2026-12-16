#include "wheel_tb6612.h"

static void _write_dir(const wheel_dev_t *this, GPIO_PinState in1, GPIO_PinState in2) {
  HAL_GPIO_WritePin(this->pins.in1_port, this->pins.in1_pin, in1);
  HAL_GPIO_WritePin(this->pins.in2_port, this->pins.in2_pin, in2);
}

static void _set_power(wheel_dev_t *this, float power) {
  if (power > 1.0f) {
    power = 1.0f;
  } else if (power < -1.0f) {
    power = -1.0f;
  }

  this->power = power;

  if (power > 0.0f) {
    _write_dir(this, GPIO_PIN_SET, GPIO_PIN_RESET);
    this->hpwm->ops->set_duty(this->hpwm, power);
  } else if (power < 0.0f) {
    _write_dir(this, GPIO_PIN_RESET, GPIO_PIN_SET);
    this->hpwm->ops->set_duty(this->hpwm, -power);
  } else {
    _write_dir(this, GPIO_PIN_RESET, GPIO_PIN_RESET);
    this->hpwm->ops->set_duty(this->hpwm, 0.0f);
  }
}

static void _brake(wheel_dev_t *this) {
  this->power = 0.0f;
  this->hpwm->ops->set_duty(this->hpwm, 0.0f);
  _write_dir(this, GPIO_PIN_SET, GPIO_PIN_SET);
}

static void _coast(wheel_dev_t *this) {
  this->power = 0.0f;
  _write_dir(this, GPIO_PIN_RESET, GPIO_PIN_RESET);
  this->hpwm->ops->set_duty(this->hpwm, 0.0f);
}

static void _enable(wheel_dev_t *this, bool enable) {
  HAL_GPIO_WritePin(this->pins.stby_port, this->pins.stby_pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
  this->enabled = enable;
}

static float _get_power(wheel_dev_t *this) {
  return this->power;
}

static uint32_t _get_counter(wheel_dev_t *this) {
  return this->henc->ops->get_counter(this->henc);
}

static int32_t _get_speed(wheel_dev_t *this) {
  return this->henc->ops->get_speed(this->henc);
}

static int32_t _get_total_cnt(wheel_dev_t *this) {
  return this->henc->ops->get_total_cnt(this->henc);
}

static void _reset_total_cnt(wheel_dev_t *this) {
  this->henc->ops->reset_total_cnt(this->henc);
}

static const wheel_dev_ops_t ops = {
  .set_power = _set_power,
  .brake = _brake,
  .coast = _coast,
  .enable = _enable,
  .get_power = _get_power,
  .get_counter = _get_counter,
  .get_speed = _get_speed,
  .get_total_cnt = _get_total_cnt,
  .reset_total_cnt = _reset_total_cnt,
};

HAL_StatusTypeDef Dev_Wheel_TB6612_Init(
  wheel_dev_t *this,
  const char *name,
  pwm_dev_t *hpwm,
  encoder_dev_t *henc,
  const wheel_tb6612_pins_t *pins) {
  if (this == NULL || hpwm == NULL || henc == NULL || pins == NULL ||
      pins->in1_port == NULL || pins->in2_port == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->hpwm = hpwm;
  this->henc = henc;
  this->pins = *pins;
  this->ops = &ops;
  this->power = 0.0f;
  this->enabled = false;

  _coast(this);
  _enable(this, true);
  return HAL_OK;
}
