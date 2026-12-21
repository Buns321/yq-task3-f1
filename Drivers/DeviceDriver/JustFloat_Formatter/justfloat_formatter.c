#include "justfloat_formatter.h"
#include <stddef.h>
#include <string.h>

static const uint8_t jf_tail[JUSTFLOAT_TAIL_LEN] = {0x00u, 0x00u, 0x80u, 0x7Fu};

static int32_t _format(const formatter_base_t *this,
                       const float *ch_data, uint8_t ch_num,
                       uint8_t *out_buf, uint16_t out_cap) {
  (void)this;
  if (ch_data == NULL || out_buf == NULL ||
      ch_num == 0u || ch_num > JUSTFLOAT_MAX_CH) {
    return -1;
  }

  uint16_t payload_len = (uint16_t)(ch_num * sizeof(float));
  uint16_t total_len = (uint16_t)(payload_len + JUSTFLOAT_TAIL_LEN);
  if (out_cap < total_len) {
    return -1;
  }

  memcpy(out_buf, ch_data, payload_len);
  memcpy(&out_buf[payload_len], jf_tail, JUSTFLOAT_TAIL_LEN);
  return (int32_t)total_len;
}

static const formatter_base_ops_t _jf_ops = {
  .format = _format,
};

static const formatter_base_t _jf_formatter = {
  .name = "justfloat",
  .ops = &_jf_ops,
  .max_frame_len = JUSTFLOAT_BUF_SIZE,
};

const formatter_base_t *JustFloat_Formatter_Get(void) {
  return &_jf_formatter;
}
