#ifndef PID_DEV_H
#define PID_DEV_H

#include "dev_hal.h"
#include <stdbool.h>

typedef struct _pid_dev_t pid_dev_t;
typedef struct _pid_dev_ops_t pid_dev_ops_t;

typedef enum _pid_mode_e {
  PID_MODE_POSITION = 0,    /* 位置式 PID (默认) */
  PID_MODE_INCREMENTAL,     /* 增量式 PID (内部累加 fb_out, 对外返回绝对控制量) */
} pid_mode_e;

typedef struct _pid_cfg_t {
  pid_mode_e mode;          /* PID 形式: 位置式 / 增量式 */
  float kp;                 /* 比例系数 Kp */
  float ki;                 /* 积分系数 Ki */
  float kd;                 /* 微分系数 Kd */
  float dt_ms;              /* 采样控制周期 Ts (单位: ms, 必须 > 0) */

  float out_min;            /* 总输出下限 (如 -1.0f 或 -v_max_cnts) */
  float out_max;            /* 总输出上限 (如  1.0f 或  v_max_cnts) */

  /* 可选改进项 (默认填 0 / false 即关闭) */
  float i_limit;            /* 积分项幅值限幅 I_max (<= 0 表示不单独限制, 位置式生效) */
  float i_sep_threshold;    /* 积分分离阈值: |err| > 阈值时暂停积分 (<= 0 关闭) */
  float deadband;           /* 误差死区阈值: |err| <= 阈值时视误差为 0 (<= 0 关闭) */
  float d_filter_beta;      /* 不完全微分低通滤波系数 beta in [0, 1), 0 为不滤波 */
  float du_max;             /* 单拍最大输出变化量限幅 (<= 0 关闭) */
  bool p_on_measurement;    /* true: 比例先行/I-P结构(对测量值取负比例); false: 对误差取比例 */
  bool d_on_measurement;    /* true: 微分先行(对测量值求负微分); false: 对误差求微分 */
  bool anti_windup;         /* true: 遇限削弱抗饱和(输出饱和时阻止同向累积) */
} pid_cfg_t;

struct _pid_dev_t {
  const char *name;
  pid_cfg_t cfg;
  const pid_dev_ops_t *ops;

  float target;             /* 当前目标设定值 r[k] */
  float measure;            /* 当前实际测量值 y[k] */
  float err;                /* 当前控制误差 e[k] */
  float out;                /* 限幅后的最终输出 u[k] */

  /* PID 专用运行状态 */
  float prev_err;           /* 上一步误差 e[k-1] */
  float prev_measure;       /* 上一步测量值 y[k-1] */

  float p_out;              /* 比例项输出 P[k] (增量式下为本拍 ΔP[k]) */
  float i_out;              /* 积分项输出 I[k] (增量式下为本拍 ΔI[k]) */
  float d_out;              /* 微分项输出 D[k] (含不完全微分低通滤波状态) */
  float ff_out;             /* 前馈项输出 u_ff[k] */
  float fb_out;             /* 增量式反馈累加器 u_fb[k] (不含前馈) */
  float delta_out;          /* 本拍控制量增量 Δu[k] */

  bool initialized;         /* 首次更新标志, 防止第一拍微分冲击 */
};

struct _pid_dev_ops_t {
  float (*update)(pid_dev_t *this, float target, float measure);
  float (*update_ff)(pid_dev_t *this, float target, float measure, float ff);
  void (*reset)(pid_dev_t *this);
  void (*set_limits)(pid_dev_t *this, float out_min, float out_max);
  void (*set_dt_ms)(pid_dev_t *this, float dt_ms);
  void (*set_gains)(pid_dev_t *this, float kp, float ki, float kd);
};

HAL_StatusTypeDef Dev_PID_Init(pid_dev_t *this, const char *name, const pid_cfg_t *cfg);

#endif // PID_DEV_H
