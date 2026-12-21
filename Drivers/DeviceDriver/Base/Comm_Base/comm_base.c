#include "comm_base.h"
#include <stddef.h>

void Dev_Comm_Base_Init(comm_base_t *this, const char *name, const comm_base_ops_t *ops) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->ops = ops;
  this->formatter = NULL;
}

void Comm_Base_SetFormatter(comm_base_t *this, const formatter_base_t *formatter) {
  if (this == NULL) {
    return;
  }
  this->formatter = formatter;
}

int32_t Comm_Base_SendFloats(comm_base_t *this, const float *ch_data, uint8_t ch_num) {
  if (this == NULL || this->ops == NULL || this->ops->send == NULL ||
      this->formatter == NULL || this->formatter->ops == NULL ||
      this->formatter->ops->format == NULL || this->formatter->max_frame_len == 0u) {
    return -1;
  }

  uint8_t tx_buf[this->formatter->max_frame_len];
  int32_t len = this->formatter->ops->format(this->formatter, ch_data, ch_num,
                                             tx_buf, this->formatter->max_frame_len);
  if (len <= 0) {
    return len;
  }
  return this->ops->send(this, tx_buf, (uint16_t)len);
}
