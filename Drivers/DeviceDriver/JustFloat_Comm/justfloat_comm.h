#ifndef _JUSTFLOAT_COMM

#include "comm_base.h"
#include <stdint.h>

#ifndef JUSTFLOAT_MAX_CH
#define JUSTFLOAT_MAX_CH    16u
#endif

#define JUSTFLOAT_TAIL_LEN  4u
#define JUSTFLOAT_BUF_SIZE  (JUSTFLOAT_MAX_CH * sizeof(float) + JUSTFLOAT_TAIL_LEN)

typedef struct _justfloat_comm_ops_t justfloat_comm_ops_t;

typedef struct _justfloat_comm_t {
  const char *name;
  comm_base_t *comm;
  uint8_t tx_buf[JUSTFLOAT_BUF_SIZE];
  const justfloat_comm_ops_t *ops;
} justfloat_comm_t;

typedef struct _justfloat_comm_ops_t {
  int32_t (*send)(justfloat_comm_t *this, const float *ch_data, uint8_t ch_num);
} justfloat_comm_ops_t;

void Dev_JustFloat_Comm_Init(justfloat_comm_t *this, const char *name, comm_base_t *comm);

#endif // _JUSTFLOAT_COMM
