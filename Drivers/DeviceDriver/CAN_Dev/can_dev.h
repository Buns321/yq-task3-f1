#ifndef CAN_DEV_H
#define CAN_DEV_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define CAN_DEV_DLC         8u

typedef struct _can_dev_ops_t can_dev_ops_t;

typedef struct _can_cfg_t {
  CAN_HandleTypeDef *hcan;
  CAN_FilterTypeDef *filter;
} can_cfg_t;

typedef struct _can_dev_t {
  const char *name;
  can_cfg_t cfg;
  const can_dev_ops_t *ops;

  CAN_TxHeaderTypeDef tx_header;
  uint8_t tx_data[CAN_DEV_DLC];

  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[CAN_DEV_DLC];
} can_dev_t;

typedef struct _can_dev_ops_t {
  HAL_StatusTypeDef (*send)(can_dev_t *this, uint32_t std_id, const uint8_t *data, uint8_t len);
  HAL_StatusTypeDef (*receive)(can_dev_t *this);
} can_dev_ops_t;

HAL_StatusTypeDef Dev_CAN_Init(can_dev_t *this, const char *name, const can_cfg_t *cfg);

#endif // CAN_DEV_H
