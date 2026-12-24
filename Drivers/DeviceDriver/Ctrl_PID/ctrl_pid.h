#ifndef CTRL_PID_H
#define CTRL_PID_H

#include "ctrl_base.h"
#include "pid_dev.h"

/* 电机开环模型与硬件固有规格 (PID 整定用) */
typedef struct _pid_design_fixed_t {
  /* 电机开环辨识参数 */
  float c_duty_per_cnts;    /* 黏滞阻尼/反电动势系数 C (duty/(cnt/s)) */
  float d_duty;             /* 库仑静摩擦死区幅值 d (duty) */
  float tau_ms;             /* 开环一阶时间常数 tau (ms) */
  float td_ms;              /* 开环纯滞后时间 Td (ms) */
  /* 硬件固有规格 */
  float ts_ms;              /* 控制/采样周期 Ts (ms) */
  float dx_min_cnt;         /* 编码器最小分辨单位 (cnt) */
  float u_max_duty;         /* 执行器最大输出幅值 (duty, 归一化占空比) */
  float v_max_cnts;         /* 位置环最大允许转速 (cnt/s) */
} pid_design_fixed_t;

/* 在线可调工程性能指标与前馈缩放系数 (PID 整定用) */
typedef struct _pid_design_spec_t {
  float alpha_v_per_s;      /* 主自由度：速度环期望衰减速率/带宽 (s^-1) */
  float zeta;               /* 速度环期望阻尼比 (无量纲, 标准 PI 默认 1.2) */
  float t_v_ms;             /* 内环等效滞后 (ms, <= 0 按 02 篇公式自动计算) */
  float dphi_max_deg;       /* 速度滤波在 alpha_v_per_s 处允许最大相位滞后 (deg, <= 0 默认 15.0) */
  float du_allow_duty;      /* 单脉冲允许控制输出抖动上限 (duty, <= 0 默认 0.03) */
  float t_smooth_ms;        /* 双环位置目标平滑时间 (ms, <= 0 关闭即 kr = 1.0) */
  bool zero_cancel;         /* 单速度环是否启用零点对消 kr */

  /* 前馈手动缩放系数（与 fixed 中的物理模型 M/C/d 相乘） */
  float vel_ff_scale;       /* 速度黏滞前馈缩放系数 (乘以 C, <= 0 关闭) */
  float acc_ff_scale;       /* 加速度惯量前馈缩放系数 (乘以 M, <= 0 关闭) */
  float deadzone_ff_scale;  /* 静摩擦死区前馈缩放系数 (乘以 d, <= 0 关闭) */
  float pos_vff_scale;      /* 位置外环指令速度前馈比例 (无量纲, <= 0 关闭) */
  float acc_ff_limit_duty;  /* 加速度前馈幅值限幅 (duty, <= 0 不限幅) */
  float ff_ramp_ratio;      /* 零速静摩擦斜坡阈值占 v_max 比例 (无量纲, <= 0 退化为符号函数) */
} pid_design_spec_t;

typedef struct _pid_design_t {
  pid_design_fixed_t fixed;  /* 固有电机模型与硬件常量 */
  pid_design_spec_t spec;          /* 在线可调工程性能指标 */
} pid_design_t;

typedef struct _wheel_ctrl_cfg_t {
  float dt_ms;                    /* 控制周期 (ms, 前馈微分 > 0 时使用) */
  bool ff_enabled;                /* 前馈总开关 (false 时关闭全部前馈项) */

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

typedef struct _ctrl_pid_ops_t ctrl_pid_ops_t;

typedef struct _ctrl_pid_t {
  ctrl_base_t base;               /* 继承抽象控制器基类 (必须为首成员) */
  const ctrl_pid_ops_t *ops;      /* PID 专属方法表 */
  wheel_ctrl_cfg_t cfg;           /* 闭环控制配置 */
  pid_dev_t vel_ctrl;             /* 速度内环 PID (值嵌入) */
  pid_dev_t pos_ctrl;             /* 位置外环 PID (值嵌入) */
  bool has_vel_ctrl;
  bool has_pos_ctrl;

  /* 目标设定值与内部平滑状态 */
  float target_speed_smooth_cnts; /* 平滑后的速度目标 (cnt/s) */
  float prev_v_ref_cnts;          /* 上一拍速度指令 (cnt/s) */
  bool ff_initialized;
  float prev_target_cnt;          /* 上一拍位置目标 (cnt) */
  bool pos_ff_initialized;
  float pos_ff_out;               /* 位置环速度前馈 (cnt/s) */

  /* pid_design 在线整定缓存 */
  bool design_inited;
  pid_design_spec_t last_spec;
  wheel_ctrl_mode_e last_mode;
} ctrl_pid_t;

struct _ctrl_pid_ops_t {
  /* 根据 design 重新整定速度/位置 PID 及前馈/滤波参数 */
  void (*update_design)(ctrl_pid_t *this, const pid_design_t *design, bool force);
  /* 重新加载控制配置（与 Init 使用相同的规范化处理并重置内嵌 PID 状态） */
  HAL_StatusTypeDef (*load_cfg)(ctrl_pid_t *this,
                                const pid_cfg_t *vel_pid_cfg,
                                const pid_cfg_t *pos_pid_cfg,
                                const wheel_ctrl_cfg_t *ctrl_cfg);
  /* 只读访问当前闭环配置（供遥测/调试读取） */
  const wheel_ctrl_cfg_t *(*get_cfg)(const ctrl_pid_t *this);
  /* 运行时开关前馈（切换时自动复位前馈微分历史，防止重启尖峰） */
  void (*set_ff_enabled)(ctrl_pid_t *this, bool enabled);
};

HAL_StatusTypeDef Dev_Ctrl_PID_Init(
  ctrl_pid_t *this,
  const char *name,
  wheel_base_t *hw,
  const pid_cfg_t *vel_pid_cfg,
  const pid_cfg_t *pos_pid_cfg,
  const wheel_ctrl_cfg_t *ctrl_cfg);

#endif // CTRL_PID_H
