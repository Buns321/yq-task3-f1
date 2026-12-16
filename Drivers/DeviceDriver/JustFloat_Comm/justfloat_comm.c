#include "justfloat_comm.h"
#include <stddef.h>
#include <string.h>

static const uint8_t jf_tail[JUSTFLOAT_TAIL_LEN] = {0x00u, 0x00u, 0x80u, 0x7Fu};

static int32_t _send(justfloat_comm_t *this, const float *ch_data, uint8_t ch_num) {
  if (this == NULL || this->cfg.comm == NULL || this->cfg.comm->ops == NULL ||
      this->cfg.comm->ops->send == NULL || ch_data == NULL ||
      ch_num == 0u || ch_num > JUSTFLOAT_MAX_CH) {
    return -1;
  }

  uint16_t payload_len = (uint16_t)(ch_num * sizeof(float));

  memcpy(this->tx_buf, ch_data, payload_len);
  memcpy(&this->tx_buf[payload_len], jf_tail, JUSTFLOAT_TAIL_LEN);

  return this->cfg.comm->ops->send(this->cfg.comm, this->tx_buf,
                                   (uint16_t)(payload_len + JUSTFLOAT_TAIL_LEN));
}

static const justfloat_comm_ops_t ops = {
  .send = _send,
};

HAL_StatusTypeDef Dev_JustFloat_Comm_Init(
  justfloat_comm_t *this, const char *name, const justfloat_comm_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->comm == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->cfg = *cfg;
  memset(this->tx_buf, 0, sizeof(this->tx_buf));
  this->ops = &ops;
  return HAL_OK;
}
