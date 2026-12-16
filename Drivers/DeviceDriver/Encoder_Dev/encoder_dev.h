#ifndef _ENCODER_DEV
#define _ENCODER_DEV

#include "stm32f1xx_hal.h"

typedef struct _encoder_dev_ops_t encoder_dev_ops_t;

typedef struct _encoder_dev_t {
  const char *name;
  TIM_HandleTypeDef *htim;
  const encoder_dev_ops_t *ops;
  uint32_t channel;
  uint32_t sample_period_ms;
  uint32_t last_counter;
  uint32_t last_tick_ms;
  int32_t speed_cnts;
  int32_t total_cnt;
} encoder_dev_t;

typedef struct _encoder_dev_ops_t {
  uint32_t (*get_counter)(encoder_dev_t *this);
  int32_t (*get_speed)(encoder_dev_t *this);
  int32_t (*get_total_cnt)(encoder_dev_t *this);
  void (*reset_total_cnt)(encoder_dev_t *this);
} encoder_dev_ops_t;

HAL_StatusTypeDef Dev_Encoder_Init(
  encoder_dev_t *this, const char *name, TIM_HandleTypeDef *htim, uint32_t channel, uint32_t sample_period_ms);

#endif
