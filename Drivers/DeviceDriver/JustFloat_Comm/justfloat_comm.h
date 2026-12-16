#ifndef JUSTFLOAT_COMM_H
#define JUSTFLOAT_COMM_H

#include "comm_base.h"
#include "stm32f1xx_hal.h"
#include <stdint.h>

#ifndef JUSTFLOAT_MAX_CH
#define JUSTFLOAT_MAX_CH    16u
#endif

#define JUSTFLOAT_TAIL_LEN  4u
#define JUSTFLOAT_BUF_SIZE  (JUSTFLOAT_MAX_CH * sizeof(float) + JUSTFLOAT_TAIL_LEN)

typedef struct _justfloat_comm_ops_t justfloat_comm_ops_t;

typedef struct _justfloat_comm_cfg_t {
  comm_base_t *comm;
} justfloat_comm_cfg_t;

typedef struct _justfloat_comm_t {
  const char *name;
  justfloat_comm_cfg_t cfg;
  uint8_t tx_buf[JUSTFLOAT_BUF_SIZE];
  const justfloat_comm_ops_t *ops;
} justfloat_comm_t;

typedef struct _justfloat_comm_ops_t {
  int32_t (*send)(justfloat_comm_t *this, const float *ch_data, uint8_t ch_num);
} justfloat_comm_ops_t;

HAL_StatusTypeDef Dev_JustFloat_Comm_Init(
  justfloat_comm_t *this, const char *name, const justfloat_comm_cfg_t *cfg);

#endif // JUSTFLOAT_COMM_H
