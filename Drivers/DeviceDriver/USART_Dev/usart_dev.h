#ifndef USART_DEV_H
#define USART_DEV_H

#include "comm_base.h"
#include "stm32f1xx_hal.h"

typedef struct _usart_cfg_t {
  UART_HandleTypeDef *huart;
  uint32_t timeout;
} usart_cfg_t;

typedef struct _usart_dev_t {
  comm_base_t base;
  usart_cfg_t cfg;
} usart_dev_t;

HAL_StatusTypeDef Dev_USART_Init(usart_dev_t *this, const char *name, const usart_cfg_t *cfg);

#endif // USART_DEV_H
