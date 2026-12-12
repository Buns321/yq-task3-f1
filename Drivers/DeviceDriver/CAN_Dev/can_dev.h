#ifndef _CAN_DEV
#define _CAN_DEV

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <sys/_intsup.h>

#define CAN_DEV_DLC         8u

typedef struct _can_ops_t can_ops_t;

typedef struct _can_dev_t {
  CAN_HandleTypeDef *hcan;
  CAN_FilterTypeDef *filter;

  const char *name;

  CAN_TxHeaderTypeDef tx_header;
  uint8_t tx_data[CAN_DEV_DLC];

  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[CAN_DEV_DLC];

  const can_ops_t *ops;
} can_dev_t;

typedef struct _can_ops_t {
  HAL_StatusTypeDef (*send)(can_dev_t *this, uint32_t std_id, const uint8_t *data, uint8_t len);
  HAL_StatusTypeDef (*receive)(can_dev_t *this);
} can_ops_t;

HAL_StatusTypeDef Dev_CAN_Init(can_dev_t *this, CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *filter, const char *name);

#endif // _CAN_DEV
