#ifndef FORMATTER_BASE_H
#define FORMATTER_BASE_H

#include <stdint.h>

typedef struct _formatter_base_t formatter_base_t;
typedef struct _formatter_base_ops_t formatter_base_ops_t;

struct _formatter_base_t {
  const char *name;
  const formatter_base_ops_t *ops;
  uint16_t max_frame_len;    /* 单帧报文最大字节数，用于分配发送临时缓冲 */
};

struct _formatter_base_ops_t {
  /* 将 float 通道序列格式化为报文写入 out_buf，返回写入字节数，
     失败或 out_buf 容量不足返回负值；实现不持有共享缓冲区 */
  int32_t (*format)(const formatter_base_t *this,
                    const float *ch_data, uint8_t ch_num,
                    uint8_t *out_buf, uint16_t out_cap);
};


#endif // FORMATTER_BASE_H
