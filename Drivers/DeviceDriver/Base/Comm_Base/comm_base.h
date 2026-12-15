#ifndef _COMM_BASE
#define _COMM_BASE

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
typedef struct _comm_base_ops_t comm_base_ops_t;

typedef struct _comm_base_t {
  const char *name;
  const comm_base_ops_t *ops;
} comm_base_t;

typedef struct _comm_base_ops_t {
  int32_t (*send)(comm_base_t *this, const uint8_t *data, uint16_t len);
  int32_t (*recv)(comm_base_t *this, uint8_t *buf, uint16_t max_len);
} comm_base_ops_t;

void Dev_Comm_Base_Init(comm_base_t *this, const char *name, const comm_base_ops_t *ops);

#endif // _COMM_BASE
