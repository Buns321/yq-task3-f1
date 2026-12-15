#ifndef _USART_DEV
#define _USART_DEV

#include "comm_base.h"

typedef struct _usart_dev_t {
  comm_base_t base;
  UART_HandleTypeDef *huart;
  uint32_t timeout;
} usart_dev_t;

void Dev_USART_Init(usart_dev_t *this, const char *name,  UART_HandleTypeDef *huart, uint32_t timeout);

#endif
