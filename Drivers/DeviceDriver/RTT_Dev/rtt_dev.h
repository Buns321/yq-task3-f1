#ifndef _RTT_DEV
#define _RTT_DEV

#include "comm_base.h"

typedef struct _rtt_dev_t {
  comm_base_t base;
  unsigned channel;
} rtt_dev_t;

void Dev_RTT_Init(rtt_dev_t *this, const char *name);

#endif // _RTT_DEV
