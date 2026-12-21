#ifndef WHEEL_BASE_H
#define WHEEL_BASE_H

#include "ctrl_base.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ==================== 抽象车轮基类 ==================== */

typedef struct _wheel_base_t wheel_base_t;
typedef struct _wheel_base_ops_t wheel_base_ops_t;

struct _wheel_base_t {
  const char *name;
  const wheel_base_ops_t *ops;  /* 子类实现的底层硬件虚表 */
  float duty_signed;            /* 带符号归一化占空比 [-1.0f, 1.0f] */
  bool enabled;
  ctrl_base_t *ctrl;            /* 当前挂载的控制器接口 (不拥有具体实现) */
};

struct _wheel_base_ops_t {
  void (*update)(wheel_base_t *this);
  void (*set_duty_signed)(wheel_base_t *this, float duty_signed);
  void (*brake)(wheel_base_t *this);
  void (*coast)(wheel_base_t *this);
  void (*enable)(wheel_base_t *this, bool enable);
  float (*get_duty_signed)(wheel_base_t *this);
  uint32_t (*get_counter_cnt)(wheel_base_t *this);
  int32_t (*get_speed_cnts)(wheel_base_t *this);
  float (*get_speed_filtered_cnts)(wheel_base_t *this);
  int32_t (*get_total_cnt)(wheel_base_t *this);
  float (*get_angle_deg)(wheel_base_t *this);
  float (*get_cnt_per_rev)(wheel_base_t *this);
  void (*set_speed_filter_k)(wheel_base_t *this, float k);
  void (*reset_total_cnt)(wheel_base_t *this);
  void (*reset_speed_filter)(wheel_base_t *this);
};

HAL_StatusTypeDef Dev_Wheel_Base_Init(
  wheel_base_t *this,
  const char *name,
  const wheel_base_ops_t *ops);

#endif // WHEEL_BASE_H
