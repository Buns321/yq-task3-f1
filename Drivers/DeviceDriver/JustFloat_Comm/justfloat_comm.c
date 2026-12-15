#include "justfloat_comm.h"
#include <stddef.h>
#include <string.h>

static const uint8_t jf_tail[JUSTFLOAT_TAIL_LEN] = {0x00u, 0x00u, 0x80u, 0x7Fu};

static int32_t _send(justfloat_comm_t *this, const float *ch_data, uint8_t ch_num) {
  if (this == NULL || this->comm == NULL || this->comm->ops == NULL ||
      this->comm->ops->send == NULL || ch_data == NULL ||
      ch_num == 0u || ch_num > JUSTFLOAT_MAX_CH) {
    return -1;
  }

  uint16_t payload_len = (uint16_t)(ch_num * sizeof(float));

  memcpy(this->tx_buf, ch_data, payload_len);
  memcpy(&this->tx_buf[payload_len], jf_tail, JUSTFLOAT_TAIL_LEN);

  return this->comm->ops->send(this->comm, this->tx_buf,
                               (uint16_t)(payload_len + JUSTFLOAT_TAIL_LEN));
}

static const justfloat_comm_ops_t ops = {
  .send = _send,
};

void Dev_JustFloat_Comm_Init(justfloat_comm_t *this, const char *name, comm_base_t *comm) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->comm = comm;
  memset(this->tx_buf, 0, sizeof(this->tx_buf));
  this->ops = &ops;
}
