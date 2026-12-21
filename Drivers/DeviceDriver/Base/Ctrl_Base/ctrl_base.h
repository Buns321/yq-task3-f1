#ifndef CTRL_BASE_H
#define CTRL_BASE_H

#include "dev_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct _wheel_base_t wheel_base_t;
typedef struct _ctrl_base_t ctrl_base_t;
typedef struct _ctrl_base_ops_t ctrl_base_ops_t;

typedef enum _wheel_ctrl_mode_e {
  WHEEL_CTRL_MODE_IDLE = 0,  /* 空闲停机，不输出闭环控制 */
  WHEEL_CTRL_MODE_SPEED,     /* 单环速度闭环 (cnt/s) */
  WHEEL_CTRL_MODE_POSITION,  /* 串级双环：位置外环 (deg) + 速度内环 (cnt/s) */
} wheel_ctrl_mode_e;

struct _ctrl_base_t {
  const char *name;
  const ctrl_base_ops_t *ops;
  wheel_base_t *hw;          /* 注入的硬件基类指针 (不拥有) */
  wheel_ctrl_mode_e mode;

  /* 公共目标设定值 */
  float target_speed_cnts;   /* 速度目标 (cnt/s) */
  float target_deg;          /* 位置目标 (deg) */

  /* 公共运行观测状态，供遥测/调试读取 */
  float target_deg_smooth;   /* 平滑后的位置目标 (deg) */
  float vel_err_cnts;        /* 速度环当前误差 (cnt/s) */
  float v_ref_cnts;          /* 当前速度环指令 (cnt/s) */
  float actual_v_cnts;       /* 实测速度 (cnt/s) */
  float actual_cnt;          /* 实测位置 (cnt) */
  float actual_deg;          /* 实测角度 (deg) */
  float angle_err_deg;       /* 角度误差 (deg) */
  float duty_out;            /* 带符号归一化占空比输出 [-1, 1] */
};

struct _ctrl_base_ops_t {
  void (*step)(ctrl_base_t *this);
  void (*reset)(ctrl_base_t *this);
  void (*set_mode)(ctrl_base_t *this, wheel_ctrl_mode_e mode);
  void (*set_target_speed_cnts)(ctrl_base_t *this, float speed_cnts);
  void (*set_target_speed_direct_cnts)(ctrl_base_t *this, float speed_cnts);
  void (*set_target_deg)(ctrl_base_t *this, float deg);
  void (*set_max_speed_cnts)(ctrl_base_t *this, float max_speed_cnts);
  void (*sample)(ctrl_base_t *this);
  void (*set_v_filter_k)(ctrl_base_t *this, float k);
};

HAL_StatusTypeDef Dev_Ctrl_Base_Init(
  ctrl_base_t *this,
  const char *name,
  const ctrl_base_ops_t *ops,
  wheel_base_t *hw);

/* 采样一次硬件状态并刷新 base 公共观测字段，供算法 step 复用 */
void Ctrl_Base_Sample(ctrl_base_t *this);

/* 配置硬件编码器速度低通系数（自动规范化到 (0, 1]，非法值按 1.0 处理） */
void Ctrl_Base_SetVFilterK(ctrl_base_t *this, float k);

#endif // CTRL_BASE_H
