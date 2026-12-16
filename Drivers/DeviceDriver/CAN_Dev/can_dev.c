#include "can_dev.h"
#include <string.h>

static HAL_StatusTypeDef _send(can_dev_t *this, uint32_t std_id, const uint8_t *data, uint8_t len) {
  if (this == NULL || this->cfg.hcan == NULL) {
    return HAL_ERROR;
  }
  if (len > CAN_DEV_DLC || (len > 0u && data == NULL)) {
    return HAL_ERROR;
  }
  if (HAL_CAN_GetTxMailboxesFreeLevel(this->cfg.hcan) == 0u) {
    return HAL_BUSY;
  }

  this->tx_header.StdId = std_id & 0x7FFu;
  this->tx_header.ExtId = 0u;
  this->tx_header.IDE = CAN_ID_STD;
  this->tx_header.RTR = CAN_RTR_DATA;
  this->tx_header.DLC = len;
  this->tx_header.TransmitGlobalTime = DISABLE;

  memset(this->tx_data, 0, sizeof(this->tx_data));
  if (len > 0u) {
    memcpy(this->tx_data, data, len);
  }

  uint32_t tx_mailbox = 0u;
  return HAL_CAN_AddTxMessage(this->cfg.hcan, &this->tx_header, this->tx_data, &tx_mailbox);
}

static HAL_StatusTypeDef _receive(can_dev_t *this) {
  if (this == NULL || this->cfg.hcan == NULL) {
    return HAL_ERROR;
  }

  uint32_t rx_fifo = CAN_RX_FIFO0;
  if (this->cfg.filter != NULL && this->cfg.filter->FilterFIFOAssignment == CAN_FILTER_FIFO1) {
    rx_fifo = CAN_RX_FIFO1;
  }

  if (HAL_CAN_GetRxFifoFillLevel(this->cfg.hcan, rx_fifo) == 0u) {
    return HAL_TIMEOUT;
  }

  memset(this->rx_data, 0, sizeof(this->rx_data));
  return HAL_CAN_GetRxMessage(this->cfg.hcan, rx_fifo, &this->rx_header, this->rx_data);
}

static const can_dev_ops_t ops = {
  .send = _send,
  .receive = _receive,
};

HAL_StatusTypeDef Dev_CAN_Init(can_dev_t *this, const char *name, const can_cfg_t *cfg) {
  if (this == NULL || cfg == NULL || cfg->hcan == NULL) {
    return HAL_ERROR;
  }

  this->name = name;
  this->cfg = *cfg;
  this->ops = &ops;

  memset(&this->tx_header, 0, sizeof(this->tx_header));
  memset(this->tx_data, 0, sizeof(this->tx_data));
  memset(&this->rx_header, 0, sizeof(this->rx_header));
  memset(this->rx_data, 0, sizeof(this->rx_data));

  this->tx_header.IDE = CAN_ID_STD;
  this->tx_header.RTR = CAN_RTR_DATA;
  this->tx_header.TransmitGlobalTime = DISABLE;

  HAL_StatusTypeDef status;
  if (this->cfg.filter != NULL) {
    status = HAL_CAN_ConfigFilter(this->cfg.hcan, this->cfg.filter);
  } else {
    CAN_FilterTypeDef default_filter = {
      .FilterBank = 0,
      .FilterMode = CAN_FILTERMODE_IDMASK,
      .FilterScale = CAN_FILTERSCALE_32BIT,
      .FilterIdHigh = 0x0000,
      .FilterIdLow = 0x0000,
      .FilterMaskIdHigh = 0x0000,
      .FilterMaskIdLow = 0x0000,
      .FilterFIFOAssignment = CAN_FILTER_FIFO0,
      .FilterActivation = CAN_FILTER_ENABLE,
      .SlaveStartFilterBank = 14,
    };
    status = HAL_CAN_ConfigFilter(this->cfg.hcan, &default_filter);
  }
  if (status != HAL_OK) {
    return status;
  }

  return HAL_CAN_Start(this->cfg.hcan);
}
