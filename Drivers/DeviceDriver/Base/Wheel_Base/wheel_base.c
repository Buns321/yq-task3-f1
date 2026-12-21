#include "wheel_base.h"
#include <stddef.h>

HAL_StatusTypeDef Dev_Wheel_Base_Init(
  wheel_base_t *this,
  const char *name,
  const wheel_base_ops_t *ops) {
  if (this == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->ops = ops;
  this->duty_signed = 0.0f;
  this->enabled = false;
  this->ctrl = NULL;

  return HAL_OK;
}
