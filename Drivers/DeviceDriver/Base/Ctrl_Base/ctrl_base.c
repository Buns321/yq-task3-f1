#include "ctrl_base.h"
#include "wheel_base.h"
#include <stddef.h>

static inline float _sanitize_filter_k(float k) {
  return (k <= 0.0f || k > 1.0f) ? 1.0f : k;
}

HAL_StatusTypeDef Dev_Ctrl_Base_Init(
  ctrl_base_t *this,
  const char *name,
  const ctrl_base_ops_t *ops,
  wheel_base_t *hw) {
  if (this == NULL || ops == NULL) {
    return HAL_ERROR;
  }

  *this = (ctrl_base_t){0};
  this->name = name;
  this->ops = ops;
  this->hw = hw;
  this->mode = WHEEL_CTRL_MODE_IDLE;
  if (hw != NULL) {
    hw->ctrl = this;
  }
  return HAL_OK;
}

void Ctrl_Base_Sample(ctrl_base_t *this) {
  if (this == NULL || this->hw == NULL || this->hw->ops == NULL) {
    return;
  }

  if (this->hw->ops->update != NULL) {
    this->hw->ops->update(this->hw);
  }
  if (this->hw->ops->get_speed_filtered_cnts != NULL) {
    this->actual_v_cnts = this->hw->ops->get_speed_filtered_cnts(this->hw);
  }
  if (this->hw->ops->get_total_cnt != NULL) {
    this->actual_cnt = (float)this->hw->ops->get_total_cnt(this->hw);
  }
  if (this->hw->ops->get_angle_deg != NULL) {
    this->actual_deg = this->hw->ops->get_angle_deg(this->hw);
  }
}

void Ctrl_Base_SetVFilterK(ctrl_base_t *this, float k) {
  if (this == NULL || this->hw == NULL || this->hw->ops == NULL) {
    return;
  }
  if (this->hw->ops->set_speed_filter_k != NULL) {
    this->hw->ops->set_speed_filter_k(this->hw, _sanitize_filter_k(k));
  }
}
