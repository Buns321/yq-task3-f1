#ifndef WHEEL_BASE_H
#define WHEEL_BASE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ==================== 抽象闭环控制器基类 ==================== */

typedef struct _ctrl_base_ops_t ctrl_base_ops_t;

typedef struct _ctrl_base_t {
  const char *name;
  const ctrl_base_ops_t *ops;

  float target;   /* 当前目标设定值 r[k] */
  float measure;  /* 当前实际测量值 y[k] */
  float err;      /* 当前控制误差 e[k] */
  float out;      /* 限幅后的最终输出 u[k] */
} ctrl_base_t;

typedef struct _ctrl_base_ops_t {
  float (*update)(ctrl_base_t *this, float target, float measure);
  float (*update_ff)(ctrl_base_t *this, float target, float measure, float ff);
  void (*reset)(ctrl_base_t *this);
  void (*set_limits)(ctrl_base_t *this, float out_min, float out_max);
  void (*set_dt)(ctrl_base_t *this, float dt);
} ctrl_base_ops_t;

void Dev_Ctrl_Base_Init(ctrl_base_t *this, const char *name, const ctrl_base_ops_t *ops);

/* ==================== 抽象车轮基类 ==================== */

typedef struct _wheel_base_t wheel_base_t;
typedef struct _wheel_base_ops_t wheel_base_ops_t;
typedef struct _wheel_ctrl_ops_t wheel_ctrl_ops_t;

typedef enum _wheel_ctrl_mode_e {
  WHEEL_CTRL_MODE_IDLE = 0,  /* 空闲停机，不输出闭环控制 */
  WHEEL_CTRL_MODE_SPEED,     /* 单环速度闭环 (cnt/s) */
  WHEEL_CTRL_MODE_POSITION,  /* 串级双环：位置外环 (deg) + 速度内环 (cnt/s) */
} wheel_ctrl_mode_e;

typedef struct _wheel_ctrl_cfg_t {
  float dt;             /* 控制周期 (s, 加速度前馈 > 0 时使用) */
  float vel_ff_k;       /* 速度黏滞前馈系数 C (<= 0 关闭) */
  float acc_ff_k;       /* 加速度惯量前馈系数 M (<= 0 关闭, 需 dt > 0) */
  float acc_ff_limit;   /* 加速度前馈幅值限幅 (<= 0 不限幅, 防阶跃尖峰) */
  float deadzone_ff;    /* 静摩擦前馈幅值 d (<= 0 关闭) */
  float ff_ramp_speed;  /* 零速附近静摩擦前馈线性过渡阈值 (cnt/s, <= 0 退化为符号函数) */
  float tar_filter_k;   /* 目标值一阶平滑系数 (0, 1] */
  float v_filter_k;     /* 速度反馈一阶低通系数 (0, 1] */
} wheel_ctrl_cfg_t;

typedef struct _wheel_ctrl_state_t {
  ctrl_base_t *vel_ctrl;
  ctrl_base_t *pos_ctrl;
  wheel_ctrl_cfg_t cfg;
  wheel_ctrl_mode_e mode;

  /* 目标设定值与内部平滑状态 */
  float target_speed;
  float target_speed_smooth;
  float target_deg;
  float target_deg_smooth;
  float prev_v_ref;
  bool ff_initialized;

  /* 运行观测状态 (只读，供遥测/调试读取) */
  float v_ref;
  float actual_v;
  float actual_cnt;
  float actual_deg;
  float angle_err;
  float ff_out;
  float power_out;
} wheel_ctrl_state_t;

struct _wheel_base_t {
  const char *name;
  const wheel_base_ops_t *ops;   /* 子类实现的底层硬件虚表 */
  const wheel_ctrl_ops_t *ctrl;  /* 基类内置的闭环控制方法表 */
  float power;                   /* [-1.0f, 1.0f] */
  bool enabled;
  wheel_ctrl_state_t ctrl_state; /* 基类内置的闭环运行状态 */
};

struct _wheel_base_ops_t {
  void (*update)(wheel_base_t *this);
  void (*set_power)(wheel_base_t *this, float power);
  void (*brake)(wheel_base_t *this);
  void (*coast)(wheel_base_t *this);
  void (*enable)(wheel_base_t *this, bool enable);
  float (*get_power)(wheel_base_t *this);
  uint32_t (*get_counter)(wheel_base_t *this);
  int32_t (*get_speed)(wheel_base_t *this);
  float (*get_speed_filtered)(wheel_base_t *this);
  int32_t (*get_total_cnt)(wheel_base_t *this);
  float (*get_angle_deg)(wheel_base_t *this);
  float (*get_cnt_per_rev)(wheel_base_t *this);
  void (*set_speed_filter_k)(wheel_base_t *this, float k);
  void (*reset_total_cnt)(wheel_base_t *this);
  void (*reset_speed_filter)(wheel_base_t *this);
};

struct _wheel_ctrl_ops_t {
  void (*step)(wheel_base_t *this);
  void (*reset)(wheel_base_t *this);
  void (*set_mode)(wheel_base_t *this, wheel_ctrl_mode_e mode);
  void (*set_target_speed)(wheel_base_t *this, float speed_cnts);
  void (*set_target_speed_direct)(wheel_base_t *this, float speed_cnts);
  void (*set_target_deg)(wheel_base_t *this, float deg);
  void (*set_max_speed)(wheel_base_t *this, float max_speed_cnts);
  void (*set_tar_filter_k)(wheel_base_t *this, float k);
  void (*set_v_filter_k)(wheel_base_t *this, float k);
};

void Dev_Wheel_Base_Init(
  wheel_base_t *this,
  const char *name,
  const wheel_base_ops_t *ops,
  ctrl_base_t *vel_ctrl,
  ctrl_base_t *pos_ctrl,
  const wheel_ctrl_cfg_t *ctrl_cfg);

#endif // WHEEL_BASE_H
