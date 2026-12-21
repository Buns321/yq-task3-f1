#include "rtt_dev.h"
#include "SEGGER_RTT.h"
#include <stdbool.h>
#include <stddef.h>

static bool s_rtt_inited = false;

static int32_t _send(comm_base_t *this, const uint8_t *data, uint16_t len) {
  rtt_dev_t *self = (rtt_dev_t *)this;
  if (self == NULL || (len > 0u && data == NULL)) {
    return -1;
  }
  if (len == 0u) {
    return 0;
  }

  unsigned written = SEGGER_RTT_Write(self->cfg.channel, data, len);
  return (written == len) ? (int32_t)written : -1;
}

static int32_t _recv(comm_base_t *this, uint8_t *buf, uint16_t max_len) {
  rtt_dev_t *self = (rtt_dev_t *)this;
  if (self == NULL || (max_len > 0u && buf == NULL)) {
    return -1;
  }
  if (max_len == 0u || !SEGGER_RTT_HasData(self->cfg.channel)) {
    return 0;
  }

  return (int32_t)SEGGER_RTT_Read(self->cfg.channel, buf, max_len);
}

static const comm_base_ops_t ops = {
  .send = _send,
  .recv = _recv,
  .send_floats = Comm_Base_SendFloats,
  .set_formatter = Comm_Base_SetFormatter,
};

HAL_StatusTypeDef Dev_RTT_Init(rtt_dev_t *this, const char *name, const rtt_cfg_t *cfg) {
  if (this == NULL || cfg == NULL) {
    return HAL_ERROR;
  }

  if (!s_rtt_inited) {
    SEGGER_RTT_Init();
    s_rtt_inited = true;
  }

  Dev_Comm_Base_Init(&this->base, name, &ops);
  this->cfg = *cfg;
  return HAL_OK;
}
