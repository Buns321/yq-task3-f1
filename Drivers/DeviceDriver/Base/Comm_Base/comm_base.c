#include "comm_base.h"

void Dev_Comm_Base_Init(comm_base_t *this, const char *name, const comm_base_ops_t *ops) {
  if (this == NULL) {
    return;
  }

  this->name = name;
  this->ops = ops;
}
