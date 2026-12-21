#include "usart_dev.h"
#include <stddef.h>

static int32_t _send(comm_base_t *this, const uint8_t *data, uint16_t len) {
  usart_dev_t *self = (usart_dev_t *)this;
  if (self == NULL || self->cfg.huart == NULL || (len > 0u && data == NULL)) {
    return -1;
  }
  if (len == 0u) {
    return 0;
  }

  HAL_StatusTypeDef status = HAL_UART_Transmit(self->cfg.huart, data, len, self->cfg.timeout);
  return (status == HAL_OK) ? (int32_t)len : -1;
}

static const comm_base_ops_t ops = {
  .send = _send,
  .recv = NULL,
  .send_floats = Comm_Base_SendFloats,
  .set_formatter = Comm_Base_SetFormatter,
};

HAL_StatusTypeDef Dev_USART_Init(usart_dev_t *this, const char *name, const usart_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->huart == NULL) {
    return HAL_ERROR;
  }

  Dev_Comm_Base_Init(&this->base, name, &ops);
  this->cfg = *cfg;
  return HAL_OK;
}
