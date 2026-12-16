#ifndef ENCODER_DEV_H
#define ENCODER_DEV_H

#include "stm32f1xx_hal.h"

typedef struct _encoder_dev_ops_t encoder_dev_ops_t;

typedef struct _encoder_cfg_t {
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  uint32_t sample_period_ms;
  float cnt_per_rev;
  float speed_filter_k;     /* 一阶低通滤波系数 (0, 1], <= 0 默认 1.0f */
} encoder_cfg_t;

typedef struct _encoder_dev_t {
  const char *name;
  encoder_cfg_t cfg;
  const encoder_dev_ops_t *ops;
  uint32_t last_counter;
  uint32_t last_tick_ms;
  int32_t speed_cnts;
  float speed_filtered;
  int32_t total_cnt;
} encoder_dev_t;

typedef struct _encoder_dev_ops_t {
  void (*update)(encoder_dev_t *this);
  uint32_t (*get_counter)(encoder_dev_t *this);
  int32_t (*get_speed)(encoder_dev_t *this);
  float (*get_speed_filtered)(encoder_dev_t *this);
  int32_t (*get_total_cnt)(encoder_dev_t *this);
  float (*get_angle_deg)(encoder_dev_t *this);
  float (*get_cnt_per_rev)(encoder_dev_t *this);
  void (*set_speed_filter_k)(encoder_dev_t *this, float k);
  void (*reset_total_cnt)(encoder_dev_t *this);
  void (*reset_filter)(encoder_dev_t *this);
} encoder_dev_ops_t;

HAL_StatusTypeDef Dev_Encoder_Init(
  encoder_dev_t *this,
  const char *name,
  const encoder_cfg_t *cfg);

#endif // ENCODER_DEV_H
