#ifndef RTT_DEV_H
#define RTT_DEV_H

#include "comm_base.h"
#include "stm32f1xx_hal.h"

typedef struct _rtt_cfg_t {
  unsigned channel;
} rtt_cfg_t;

typedef struct _rtt_dev_t {
  comm_base_t base;
  rtt_cfg_t cfg;
} rtt_dev_t;

HAL_StatusTypeDef Dev_RTT_Init(rtt_dev_t *this, const char *name, const rtt_cfg_t *cfg);

#endif // RTT_DEV_H
