#ifndef COMM_BASE_H
#define COMM_BASE_H

#include "formatter_base.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct _comm_base_ops_t comm_base_ops_t;

typedef struct _comm_base_t {
  const char *name;
  const comm_base_ops_t *ops;
  const formatter_base_t *formatter;  /* 当前挂载的报文格式化器 (不拥有) */
} comm_base_t;

typedef struct _comm_base_ops_t {
  int32_t (*send)(comm_base_t *this, const uint8_t *data, uint16_t len);
  int32_t (*recv)(comm_base_t *this, uint8_t *buf, uint16_t max_len);
  int32_t (*send_floats)(comm_base_t *this, const float *ch_data, uint8_t ch_num);
  void (*set_formatter)(comm_base_t *this, const formatter_base_t *formatter);
} comm_base_ops_t;

void Dev_Comm_Base_Init(comm_base_t *this, const char *name, const comm_base_ops_t *ops);

/* 通用方法实现：用挂载的格式化器打包 float 通道序列并经本设备发送 */
int32_t Comm_Base_SendFloats(comm_base_t *this, const float *ch_data, uint8_t ch_num);

/* 挂载报文格式化器（不拥有） */
void Comm_Base_SetFormatter(comm_base_t *this, const formatter_base_t *formatter);

#endif // COMM_BASE_H
