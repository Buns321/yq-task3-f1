#ifndef WHEEL_BASE_H
#define WHEEL_BASE_H

#include "pid_dev.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ==================== 抽象车轮基类 ==================== */

typedef struct _wheel_base_t wheel_base_t;
typedef struct _wheel_base_ops_t wheel_base_ops_t;
typedef struct _wheel_ctrl_t wheel_ctrl_t;
typedef struct _wheel_ctrl_ops_t wheel_ctrl_ops_t;

typedef enum _wheel_ctrl_mode_e {
  WHEEL_CTRL_MODE_IDLE = 0,  /* 空闲停机，不输出闭环控制 */
  WHEEL_CTRL_MODE_SPEED,     /* 单环速度闭环 (cnt/s) */
  WHEEL_CTRL_MODE_POSITION,  /* 串级双环：位置外环 (deg) + 速度内环 (cnt/s) */
} wheel_ctrl_mode_e;

typedef struct _wheel_ctrl_cfg_t {
  float dt_ms;                    /* 控制周期 (ms, 前馈微分 > 0 时使用) */
  float vel_ff_duty_per_cnts;     /* 速度黏滞前馈系数 C (duty/(cnt/s), <= 0 关闭) */
  float acc_ff_duty_per_cnts2;    /* 加速度惯量前馈系数 M (duty/(cnt/s^2), <= 0 关闭, 需 dt_ms > 0) */
  float acc_ff_limit_duty;        /* 加速度前馈幅值限幅 (duty, <= 0 不限幅, 防阶跃尖峰) */
  float pos_vff_k;                /* 位置外环指令速度前馈比例 (无量纲, <= 0 关闭, 需 dt_ms > 0) */
  float pos_vff_limit_cnts;       /* 位置外环速度前馈限幅 (cnt/s, <= 0 不单独限幅) */
  float pos_vff_filter_k;         /* 位置外环速度前馈一阶低通系数 (无量纲, (0, 1]) */
  float deadzone_ff_duty;         /* 静摩擦前馈幅值 d (duty, <= 0 关闭) */
  float ff_ramp_speed_cnts;       /* 零速附近静摩擦前馈线性过渡阈值 (cnt/s, <= 0 退化为符号函数) */
  float tar_filter_k;             /* 目标值一阶平滑系数 (无量纲, (0, 1]) */
} wheel_ctrl_cfg_t;

struct _wheel_ctrl_t {
  wheel_ctrl_cfg_t cfg;
  const wheel_ctrl_ops_t *ops;
  pid_dev_t vel_ctrl;             /* 速度内环 PID (值嵌入) */
  pid_dev_t pos_ctrl;             /* 位置外环 PID (值嵌入) */
  bool has_vel_ctrl;
  bool has_pos_ctrl;
  wheel_ctrl_mode_e mode;

  /* 目标设定值与内部平滑状态 */
  float target_speed_cnts;        /* 速度目标 (cnt/s) */
  float target_speed_smooth_cnts; /* 平滑后的速度目标 (cnt/s) */
  float target_deg;               /* 位置目标 (deg) */
  float target_deg_smooth;        /* 平滑后的位置目标 (deg) */
  float prev_v_ref_cnts;          /* 上一拍速度指令 (cnt/s) */
  bool ff_initialized;
  float prev_target_cnt;          /* 上一拍位置目标 (cnt) */
  bool pos_ff_initialized;

  /* 运行观测状态 (只读，供遥测/调试读取) */
  float v_ref_cnts;               /* 速度环指令 (cnt/s) */
  float actual_v_cnts;            /* 实测速度 (cnt/s) */
  float actual_cnt;               /* 实测位置 (cnt) */
  float actual_deg;               /* 实测角度 (deg) */
  float angle_err_deg;            /* 角度误差 (deg) */
  float pos_ff_out;               /* 位置环速度前馈 (cnt/s) */
  float ff_out;                   /* 速度环物理前馈 (duty) */
  float duty_out;                 /* 带符号归一化占空比输出 [-1, 1] */
};

struct _wheel_base_t {
  const char *name;
  const wheel_base_ops_t *ops;  /* 子类实现的底层硬件虚表 */
  float duty_signed;            /* 带符号归一化占空比 [-1.0f, 1.0f] */
  bool enabled;
  wheel_ctrl_t ctrl;            /* 基类内置的闭环控制子对象 */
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

struct _wheel_ctrl_ops_t {
  void (*step)(wheel_ctrl_t *this);
  void (*reset)(wheel_ctrl_t *this);
  void (*set_mode)(wheel_ctrl_t *this, wheel_ctrl_mode_e mode);
  void (*set_target_speed_cnts)(wheel_ctrl_t *this, float speed_cnts);
  void (*set_target_speed_direct_cnts)(wheel_ctrl_t *this, float speed_cnts);
  void (*set_target_deg)(wheel_ctrl_t *this, float deg);
  void (*set_max_speed_cnts)(wheel_ctrl_t *this, float max_speed_cnts);
  void (*set_tar_filter_k)(wheel_ctrl_t *this, float k);
  void (*set_v_filter_k)(wheel_ctrl_t *this, float k);
};

HAL_StatusTypeDef Dev_Wheel_Base_Init(
  wheel_base_t *this,
  const char *name,
  const wheel_base_ops_t *ops,
  const pid_cfg_t *vel_pid_cfg,
  const pid_cfg_t *pos_pid_cfg,
  const wheel_ctrl_cfg_t *ctrl_cfg);

#endif // WHEEL_BASE_H
