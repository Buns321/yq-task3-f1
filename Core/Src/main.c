/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "justfloat_comm.h"
#include "pid_dev.h"
#include "rtt_dev.h"
#include "wheel_tb6612.h"
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// 统一控制周期与电机模型常量
/* 电机开环模型常量 (时间统一 ms, 参与公式时用 DEV_MS_TO_S 换算) */
#define MOTOR_C_DUTY_PER_CNTS   1.0127e-4f  /* 黏滞/反电动势系数 C (duty/(cnt/s)) */
#define MOTOR_D_DUTY            0.0220f     /* 库仑静摩擦死区 d (duty) */
#define MOTOR_TAU_MS            90.6f       /* 开环一阶时间常数 tau (ms) */
#define MOTOR_TD_MS             6.36f       /* 开环纯滞后 Td (ms) */
#define MOTOR_M_DUTY_PER_CNTS2  (MOTOR_C_DUTY_PER_CNTS * MOTOR_TAU_MS * DEV_MS_TO_S)  /* 惯量系数 M (duty/(cnt/s^2)) */

#define CTRL_PERIOD_MS  5u

#define CAL_STEPS       5u
#define CAL_STEP_TICKS  500u  // 每段 2.5s (500 * 5ms)

typedef struct _pid_design_t {
  struct _pid_design_fixed_t {
    /* 电机开环辨识参数 */
    float c_duty_per_cnts; /* 黏滞阻尼/反电动势系数 C (duty/(cnt/s)) */
    float d_duty;          /* 库仑静摩擦死区幅值 d (duty) */
    float tau_ms;          /* 开环一阶时间常数 tau (ms) */
    float td_ms;           /* 开环纯滞后时间 Td (ms) */
    /* 硬件固有规格 */
    float ts_ms;           /* 控制/采样周期 Ts (ms) */
    float dx_min_cnt;      /* 编码器最小分辨单位 (cnt) */
    float u_max_duty;      /* 执行器最大输出幅值 (duty, 归一化占空比) */
    float v_max_cnts;      /* 位置环最大允许转速 (cnt/s) */
  } fixed;                 /* 固有电机模型与硬件参数 */

  struct _pid_design_spec_t {
    float alpha_v_per_s;   /* 主自由度：速度环期望衰减速率/带宽 (s^-1) */
    float zeta;            /* 速度环期望阻尼比 (无量纲, 标准 PI 默认 1.2) */
    float t_v_ms;          /* 内环等效滞后 (ms, <= 0 按 02 篇公式自动计算) */
    float dphi_max_deg;    /* 速度滤波在 alpha_v_per_s 处允许最大相位滞后 (deg) */
    float du_allow_duty;   /* 单脉冲允许控制输出抖动上限 (duty) */
    float t_smooth_ms;     /* 双环位置目标平滑时间 (ms, <= 0 关闭即 kr = 1.0) */
    bool zero_cancel;      /* 单速度环是否启用零点对消 kr */
  } spec;                  /* 可调工程性能指标 */
} pid_design_t;

typedef enum _ref_mode_e {
  REF_MODE_MANUAL = 0,  // 手动滑块 / 阶跃直控 (target_deg)
  REF_MODE_RAMP,        // 往返斜坡跟随 (恒速跟随误差测试)
  REF_MODE_SINE,        // 正弦波跟随 (动态滞后与过零测试)
} ref_mode_e;

typedef struct _ref_gen_t {
  ref_mode_e mode;
  float center_deg;     // 波形中心角 (切入时对齐当前实际角度)
  float amp_deg;        // 幅值 (deg, ±amp_deg)
  float freq_hz;        // 正弦频率 (Hz)
  float ramp_dps;       // 斜坡速率 (deg/s)
  float phase_rad;      // 正弦相位 [0, 2*pi)
  float ramp_offset_deg;    // 斜坡当前相对偏移 [-amp_deg, +amp_deg]
  float ramp_dir;       // 斜坡方向 (+1.0f / -1.0f)
} ref_gen_t;

typedef struct _vel_ref_gen_t {
  ref_mode_e mode;
  float amp_v_cnts;          // 幅值 (cnt/s, ±amp_v_cnts)
  float freq_hz;        // 正弦频率 (Hz)
  float ramp_acc_cnts_per_s2;       // 斜坡加速度 (cnt/s^2)
  float phase_rad;      // 正弦相位 [0, 2*pi)
  float ramp_v_cnts;         // 斜坡当前目标速度 [-amp_v_cnts, +amp_v_cnts]
  float ramp_dir;       // 斜坡方向 (+1.0f / -1.0f)
} vel_ref_gen_t;

typedef struct _wheel_unit_t {
  pwm_dev_t pwm;
  encoder_dev_t enc;
  pid_dev_t pid_v;
  pid_dev_t pid_x;
  wheel_tb6612_t dev;

  bool use_dual_loop;   // PA1: H -> 双环, L -> 单速度环
  float target_v_cnts;
  float target_deg;
  pid_design_t design;
  ref_gen_t ref;
  vel_ref_gen_t vel_ref;
} wheel_unit_t;

typedef struct _comm_unit_t {
  rtt_dev_t rtt;
  justfloat_comm_t jf;
} comm_unit_t;

typedef struct _cal_data_t {
  float duty;           // 该标定段施加的带符号占空比 [-1, 1]
  int32_t steady_speed; // 稳态速度 (cnt/s)
  int32_t t50_ms;       // 首次到达 50% 变化量的时刻 (ms)
  int32_t t632_ms;      // 首次到达 63.2% 变化量的时刻 (ms, 单点法 tau)
  int32_t t90_ms;       // 首次到达 90% 变化量的时刻 (ms)
  float tau_2pt_ms;     // 两点法时间常数 (t90 - t50) / ln(5) (ms)
  float td_ms;          // 两点法纯滞后 t50 - ln(2) * tau_2pt (ms)
} cal_data_t;

typedef struct _cal_ctx_t {
  bool is_enabled;
  uint8_t cnt;
  uint32_t tick_cnt;
  int32_t step_v0_cnts;
  int32_t speed_log_cnts[CAL_STEP_TICKS];
  cal_data_t datas[CAL_STEPS];
} cal_ctx_t;

static const pid_design_t default_pid_design = {
  .fixed = {
    .c_duty_per_cnts = MOTOR_C_DUTY_PER_CNTS,
    .d_duty          = MOTOR_D_DUTY,
    .tau_ms          = MOTOR_TAU_MS,
    .td_ms           = MOTOR_TD_MS,
    .ts_ms           = (float)CTRL_PERIOD_MS,
    .dx_min_cnt      = 1.0f,
    .u_max_duty      = 1.0f,
    .v_max_cnts      = 4000.0f,
  },
  .spec = {
    .alpha_v_per_s = 20.0f,
    .zeta          = 1.2f,
    .t_v_ms        = 16.0f,
    .dphi_max_deg  = 15.0f,
    .du_allow_duty = 0.03f,
    .t_smooth_ms   = 0.0f,
    .zero_cancel   = false,
  },
};

static wheel_unit_t wel = {0};
static comm_unit_t comm = {0};
static cal_ctx_t cal = {0};

static volatile bool pid_ctrl_flag = false;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void update_pid_design(bool force) {
  static bool inited = false;
  static pid_design_t last_design;
  static wheel_ctrl_mode_e last_mode;

  const struct _pid_design_fixed_t *f = &wel.design.fixed;
  const struct _pid_design_spec_t *s = &wel.design.spec;
  wheel_ctrl_mode_e cur_mode = wel.dev.base.ctrl.mode;

  if (!force && inited) {
    const struct _pid_design_fixed_t *lf = &last_design.fixed;
    const struct _pid_design_spec_t *ls = &last_design.spec;

    bool design_equal =
        (f->c_duty_per_cnts == lf->c_duty_per_cnts) &&
        (f->d_duty == lf->d_duty) &&
        (f->tau_ms == lf->tau_ms) &&
        (f->td_ms == lf->td_ms) &&
        (f->ts_ms == lf->ts_ms) &&
        (f->dx_min_cnt == lf->dx_min_cnt) &&
        (f->u_max_duty == lf->u_max_duty) &&
        (f->v_max_cnts == lf->v_max_cnts) &&
        (s->alpha_v_per_s == ls->alpha_v_per_s) &&
        (s->zeta == ls->zeta) &&
        (s->t_v_ms == ls->t_v_ms) &&
        (s->dphi_max_deg == ls->dphi_max_deg) &&
        (s->du_allow_duty == ls->du_allow_duty) &&
        (s->t_smooth_ms == ls->t_smooth_ms) &&
        (s->zero_cancel == ls->zero_cancel);

    if (design_equal && (!s->zero_cancel || cur_mode == last_mode)) {
      return;
    }
  }

  const float ts_s = f->ts_ms * DEV_MS_TO_S;
  const float tau_s = f->tau_ms * DEV_MS_TO_S;
  const float td_s = f->td_ms * DEV_MS_TO_S;

  float m = f->c_duty_per_cnts * tau_s;
  float kpv = 2.0f * s->zeta * m * s->alpha_v_per_s - f->c_duty_per_cnts;
  if (kpv < 0.0f) {
    kpv = 0.0f;
  }
  float kiv = m * s->alpha_v_per_s * s->alpha_v_per_s;

  float tv = 0.0f;
  if (s->t_v_ms > 0.0f) {
    tv = s->t_v_ms * DEV_MS_TO_S;
  } else if (s->zero_cancel) {
    tv = (s->alpha_v_per_s > 1e-6f) ? (2.0f * s->zeta / s->alpha_v_per_s + td_s) : td_s;
  } else {
    float denom = tau_s * s->alpha_v_per_s * s->alpha_v_per_s;
    tv = (denom > 1e-6f) ? (1.0f / denom + td_s) : td_s;
  }
  float kpx_tv = (tv > 0.001f) ? (1.0f / (4.0f * tv)) : 0.0f;
  float kpx_brk = (m * f->v_max_cnts > 1e-9f)
                  ? ((f->u_max_duty + f->c_duty_per_cnts * f->v_max_cnts + f->d_duty) /
                     (m * f->v_max_cnts))
                  : kpx_tv;
  float kpx = (kpx_tv < kpx_brk) ? kpx_tv : kpx_brk;

  float dphi_deg = s->dphi_max_deg;
  if (dphi_deg < 5.0f) dphi_deg = 5.0f;
  if (dphi_deg > 45.0f) dphi_deg = 45.0f;
  float dphi_rad = dphi_deg * 0.0174532925f;
  float kv_lo = 1.0f - expf(-(s->alpha_v_per_s * ts_s) / tanf(dphi_rad));
  float kv_hi = (kpv * f->dx_min_cnt > 1e-9f)
                ? ((s->du_allow_duty * ts_s) / (kpv * f->dx_min_cnt))
                : 1.0f;
  if (kv_lo < 0.05f) kv_lo = 0.05f;
  if (kv_lo > 1.0f) kv_lo = 1.0f;
  if (kv_hi < 0.05f) kv_hi = 0.05f;
  if (kv_hi > 1.0f) kv_hi = 1.0f;
  float kv = (kv_lo <= kv_hi) ? sqrtf(kv_lo * kv_hi) : (0.5f * (kv_lo + kv_hi));
  if (kv < 0.05f) kv = 0.05f;
  if (kv > 1.0f) kv = 1.0f;

  float kr = 1.0f;
  if (cur_mode == WHEEL_CTRL_MODE_SPEED && s->zero_cancel && kpv > 1e-9f) {
    kr = 1.0f - expf(-(kiv / kpv) * ts_s);
  } else if (s->t_smooth_ms > 0.0f) {
    kr = 1.0f - expf(-3.0f * ts_s / (s->t_smooth_ms * DEV_MS_TO_S));
  }
  if (kr < 0.01f) kr = 0.01f;
  if (kr > 1.0f) kr = 1.0f;

  wel.pid_v.ops->set_gains(&wel.pid_v, kpv, kiv, wel.pid_v.cfg.kd);
  wel.pid_x.ops->set_gains(&wel.pid_x, kpx, 0.0f, 0.0f);
  wel.dev.base.ctrl.ops->set_v_filter_k(&wel.dev.base.ctrl, kv);
  wel.dev.base.ctrl.ops->set_tar_filter_k(&wel.dev.base.ctrl, kr);

  last_design = wel.design;
  last_mode = cur_mode;
  inited = true;
}

static void init_devs(void) {
  static const pid_cfg_t pid_cfg_v = {
    .mode             = PID_MODE_POSITION,
    .kp               = 3.39e-4f,
    .ki               = 3.67e-3f,
    .kd               = 0.0f,
    .dt_ms             = (float)CTRL_PERIOD_MS,
    .out_min          = -1.0f,
    .out_max          =  1.0f,
    .i_sep_threshold  = 0.0f,
    .d_filter_beta    = 0.0f,
    .d_on_measurement = false,
    .anti_windup      = true,
  };

  static const pid_cfg_t pid_cfg_x = {
    .mode        = PID_MODE_POSITION,
    .kp          = 15.625f,
    .dt_ms       = (float)CTRL_PERIOD_MS,
    .out_min     = -4000.0f,
    .out_max     =  4000.0f,
    .deadband    = 1.0f,
    .anti_windup = true,
  };

  static const pwm_cfg_t wel_pwm_cfg = {
    .htim    = &htim3,
    .channel = TIM_CHANNEL_1,
  };

  static const encoder_cfg_t wel_enc_cfg = {
    .htim             = &htim1,
    .channel          = TIM_CHANNEL_ALL,
    .sample_period_ms = CTRL_PERIOD_MS,
    .cnt_per_rev      = 1560.0f,
  };

  static const wheel_tb6612_cfg_t wel_cfg = {
    .hpwm = &wel.pwm,
    .henc = &wel.enc,
    .pins = {
      .in1_port  = TB6612_AIN1_GPIO_Port,
      .in1_pin   = TB6612_AIN1_Pin,
      .in2_port  = TB6612_AIN2_GPIO_Port,
      .in2_pin   = TB6612_AIN2_Pin,
      .stby_port = TB6612_STBY_GPIO_Port,
      .stby_pin  = TB6612_STBY_Pin,
    },
    .vel_ctrl = &wel.pid_v,
    .pos_ctrl = &wel.pid_x,
    .ctrl_cfg = {
      .dt_ms             = (float)CTRL_PERIOD_MS,
      .vel_ff_duty_per_cnts         = MOTOR_C_DUTY_PER_CNTS,
      .acc_ff_duty_per_cnts2         = MOTOR_M_DUTY_PER_CNTS2,
      .acc_ff_limit_duty     = 0.18f,
      .pos_vff_k        = 1.0f,
      .pos_vff_limit_cnts    = 4000.0f,
      .pos_vff_filter_k = 0.35f,
      .deadzone_ff_duty      = MOTOR_D_DUTY,
      .ff_ramp_speed_cnts    = 200.0f,
      .tar_filter_k     = 1.0f,
      .v_filter_k       = 0.36f,
    },
  };

  static const rtt_cfg_t rtt_cfg = {
    .channel = 0u,
  };

  static const justfloat_comm_cfg_t jf_cfg = {
    .comm = &comm.rtt.base,
  };

  static const float cal_duties[CAL_STEPS] = {1.0f, 0.2f, 0.8f, 0.5f, 1.0f};
  for (uint32_t i = 0; i < CAL_STEPS; i++) {
    cal.datas[i].duty = cal_duties[i];
  }

  wel.target_v_cnts = 4000.0f;
  wel.design = default_pid_design;
  wel.ref = (ref_gen_t){
    .mode     = REF_MODE_MANUAL,
    .amp_deg  = 180.0f,
    .freq_hz  = 0.5f,
    .ramp_dps = 360.0f,
    .ramp_dir = 1.0f,
  };
  wel.vel_ref = (vel_ref_gen_t){
    .mode     = REF_MODE_MANUAL,
    .amp_v_cnts    = 4000.0f,
    .freq_hz  = 0.5f,
    .ramp_acc_cnts_per_s2 = 4000.0f,
    .ramp_dir = 1.0f,
  };

  Dev_PID_Init(&wel.pid_v, "pid_v", &pid_cfg_v);
  Dev_PID_Init(&wel.pid_x, "pid_x", &pid_cfg_x);
  Dev_PWM_Init(&wel.pwm, "wel_pwm", &wel_pwm_cfg);
  Dev_Encoder_Init(&wel.enc, "wel_enc", &wel_enc_cfg);
  Dev_Wheel_TB6612_Init(&wel.dev, "main_wel", &wel_cfg);
  update_pid_design(true);
  Dev_RTT_Init(&comm.rtt, "rtt_jf", &rtt_cfg);
  Dev_JustFloat_Comm_Init(&comm.jf, "vofa", &jf_cfg);

  HAL_TIM_Base_Start_IT(&htim4);
}

static void pos_ref_gen_set_mode(ref_mode_e mode) {
  wel.ref.mode = mode;
  wel.ref.phase_rad = 0.0f;
  wel.ref.ramp_offset_deg = 0.0f;
  wel.ref.ramp_dir = 1.0f;

  if (mode != REF_MODE_MANUAL) {
    wel.vel_ref.mode = REF_MODE_MANUAL;
    if (wel.dev.base.ctrl.mode != WHEEL_CTRL_MODE_POSITION) {
      wel.use_dual_loop = true;
      wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_POSITION);
      wel.dev.base.ctrl.ops->set_max_speed_cnts(&wel.dev.base.ctrl, wel.target_v_cnts);
    }
    wel.ref.center_deg = wel.dev.base.ctrl.actual_deg;
    wel.target_deg = wel.ref.center_deg;
    wel.dev.base.ctrl.ops->set_target_deg(&wel.dev.base.ctrl, wel.target_deg);
  }
}

static void vel_ref_gen_set_mode(ref_mode_e mode) {
  wel.vel_ref.mode = mode;
  wel.vel_ref.phase_rad = 0.0f;
  wel.vel_ref.ramp_v_cnts = 0.0f;
  wel.vel_ref.ramp_dir = 1.0f;

  if (mode != REF_MODE_MANUAL) {
    wel.ref.mode = REF_MODE_MANUAL;
    if (wel.dev.base.ctrl.mode != WHEEL_CTRL_MODE_SPEED) {
      wel.use_dual_loop = false;
      wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_SPEED);
    }
    wel.target_v_cnts = 0.0f;
    wel.dev.base.ctrl.ops->set_target_speed_cnts(&wel.dev.base.ctrl, 0.0f);
  }
}

static void update_ref_gen(void) {
  const float dt_s = (float)CTRL_PERIOD_MS * DEV_MS_TO_S;
  const float two_pi = 6.2831853f;

  if (wel.dev.base.ctrl.mode == WHEEL_CTRL_MODE_POSITION &&
      wel.ref.mode != REF_MODE_MANUAL) {
    if (wel.ref.mode == REF_MODE_RAMP) {
      wel.ref.ramp_offset_deg += wel.ref.ramp_dir * wel.ref.ramp_dps * dt_s;
      if (wel.ref.ramp_offset_deg >= wel.ref.amp_deg) {
        wel.ref.ramp_offset_deg = wel.ref.amp_deg;
        wel.ref.ramp_dir = -1.0f;
      } else if (wel.ref.ramp_offset_deg <= -wel.ref.amp_deg) {
        wel.ref.ramp_offset_deg = -wel.ref.amp_deg;
        wel.ref.ramp_dir = 1.0f;
      }
      wel.target_deg = wel.ref.center_deg + wel.ref.ramp_offset_deg;
    } else if (wel.ref.mode == REF_MODE_SINE) {
      wel.ref.phase_rad += two_pi * wel.ref.freq_hz * dt_s;
      if (wel.ref.phase_rad >= two_pi) {
        wel.ref.phase_rad -= two_pi;
      }
      wel.target_deg = wel.ref.center_deg + wel.ref.amp_deg * sinf(wel.ref.phase_rad);
    }

    wel.dev.base.ctrl.ops->set_target_deg(&wel.dev.base.ctrl, wel.target_deg);
  } else if (wel.dev.base.ctrl.mode == WHEEL_CTRL_MODE_SPEED &&
             wel.vel_ref.mode != REF_MODE_MANUAL) {
    if (wel.vel_ref.mode == REF_MODE_RAMP) {
      wel.vel_ref.ramp_v_cnts += wel.vel_ref.ramp_dir * wel.vel_ref.ramp_acc_cnts_per_s2 * dt_s;
      if (wel.vel_ref.ramp_v_cnts >= wel.vel_ref.amp_v_cnts) {
        wel.vel_ref.ramp_v_cnts = wel.vel_ref.amp_v_cnts;
        wel.vel_ref.ramp_dir = -1.0f;
      } else if (wel.vel_ref.ramp_v_cnts <= -wel.vel_ref.amp_v_cnts) {
        wel.vel_ref.ramp_v_cnts = -wel.vel_ref.amp_v_cnts;
        wel.vel_ref.ramp_dir = 1.0f;
      }
      wel.target_v_cnts = wel.vel_ref.ramp_v_cnts;
    } else if (wel.vel_ref.mode == REF_MODE_SINE) {
      wel.vel_ref.phase_rad += two_pi * wel.vel_ref.freq_hz * dt_s;
      if (wel.vel_ref.phase_rad >= two_pi) {
        wel.vel_ref.phase_rad -= two_pi;
      }
      wel.target_v_cnts = wel.vel_ref.amp_v_cnts * sinf(wel.vel_ref.phase_rad);
    }

    wel.dev.base.ctrl.ops->set_target_speed_cnts(&wel.dev.base.ctrl, wel.target_v_cnts);
  }
}

//------------------------------------------------------------------------------
// 报文格式: [0xAA] [cmd_id] [float 4B 小端] [0x55]
//------------------------------------------------------------------------------
// 0x00~0x0F 模式/目标:      0x00 = mode(0:IDLE,1:SPEED,2:POS),
//                           0x01 = target_v_cnts,
//                           0x02 = target_deg,
//                           0x03 = ctrl_reset,
//                           0x04 = reset_angle,
//                           0x0F = reset_all
//------------------------------------------------------------------------------
// 0x10~0x1F 模型整定:       0x10 = alpha_v_per_s,
//                           0x11 = zeta,
//                           0x12 = t_v_ms (ms)
//------------------------------------------------------------------------------
// 0x20~0x2F 速度环 pid_v:   0x20 = kp,
//                           0x21 = ki,
//                           0x22 = kd,
//                           0x23 = mode (0:POS, 1:INC),
//                           0x24 = i_limit,
//                           0x25 = i_sep,
//                           0x26 = deadband,
//                           0x27 = d_beta,
//                           0x28 = du_max,
//                           0x29 = d_on_meas,
//                           0x2A = anti_windup
//------------------------------------------------------------------------------
// 0x30~0x3F 位置环 pid_x:   0x30 = kp,
//                           0x31 = ki,
//                           0x32 = kd,
//                           0x33 = mode (0:POS, 1:INC),
//                           0x34 = i_limit,
//                           0x35 = i_sep,
//                           0x36 = deadband,
//                           0x37 = d_beta,
//                           0x38 = du_max,
//                           0x39 = d_on_meas,
//                           0x3A = anti_windup
//------------------------------------------------------------------------------
// 0x40~0x4F 滤波:           0x40 = tar_filter_k,
//                           0x41 = v_filter_k,
//                           0x42 = pos_vff_filter_k
//------------------------------------------------------------------------------
// 0x50~0x5F 前馈:           0x50 = deadzone_ff_duty,
//                           0x51 = ff_ramp_speed_cnts,
//                           0x52 = vel_ff_duty_per_cnts,
//                           0x53 = acc_ff_duty_per_cnts2,
//                           0x54 = acc_ff_limit_duty,
//                           0x55 = pos_vff_k,
//                           0x56 = pos_vff_limit_cnts
//------------------------------------------------------------------------------
// 0x60~0x6F 位置跟随信号源: 0x60 = ref_mode (0:MANUAL, 1:RAMP, 2:SINE),
//                           0x61 = amp_deg,
//                           0x62 = freq_hz,
//                           0x63 = ramp_dps
//------------------------------------------------------------------------------
// 0x70~0x7F 速度跟随信号源: 0x70 = vel_ref_mode (0:MANUAL, 1:RAMP, 2:SINE),
//                           0x71 = amp_v_cnts (cnt/s),
//                           0x72 = vel_freq_hz (Hz),
//                           0x73 = ramp_acc_cnts_per_s2 (cnt/s^2)
//------------------------------------------------------------------------------
static void poll_rtt_cmd(void) {
  static uint8_t frame[7];
  static uint8_t idx = 0;

  uint8_t buf[128];
  uint8_t loops = 0;

  // 一次尽量排空 RTT 下行缓冲，保证始终拿到最新目标值，同时限制最大轮数防饿死 5ms 控制环
  while (loops++ < 16u) {
    int32_t n = comm.rtt.base.ops->recv(&comm.rtt.base, buf, sizeof(buf));
    if (n <= 0) {
      break;
    }

    for (int32_t i = 0; i < n; i++) {
      uint8_t b = buf[i];
      if (idx == 0u && b != 0xAAu) {
        continue;
      }
      frame[idx++] = b;
      if (idx < 7u) {
        continue;
      }

      if (frame[6] == 0x55u) {
        float val = 0.0f;
        memcpy(&val, &frame[2], sizeof(float));
        if (val == val) { // 过滤 NaN
          switch (frame[1]) {
            /* ---------- 0x00~0x0F: 模式与目标 ---------- */
            case 0x00u:                                  // 0x00 -> set mode (0=IDLE, 1=SPEED, 2=POSITION)
              if (val < 0.5f) {
                wel.ref.mode = REF_MODE_MANUAL;
                wel.vel_ref.mode = REF_MODE_MANUAL;
                wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_IDLE);
              } else if (val < 1.5f) {
                wel.ref.mode = REF_MODE_MANUAL;
                wel.vel_ref.mode = REF_MODE_MANUAL;
                wel.use_dual_loop = false;
                wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_SPEED);
                wel.dev.base.ctrl.ops->set_target_speed_cnts(&wel.dev.base.ctrl, wel.target_v_cnts);
              } else {
                wel.vel_ref.mode = REF_MODE_MANUAL;
                wel.use_dual_loop = true;
                wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_POSITION);
                wel.dev.base.ctrl.ops->set_max_speed_cnts(&wel.dev.base.ctrl, wel.target_v_cnts);
                wel.target_deg = wel.dev.base.ctrl.target_deg;
              }
              break;
            case 0x01u:                                  // 0x01 -> set target_v_cnts / max_speed_cnts
              if (val > 10000.0f) val = 10000.0f;
              if (val < -10000.0f) val = -10000.0f;
              wel.target_v_cnts = val;
              if (wel.dev.base.ctrl.mode == WHEEL_CTRL_MODE_POSITION) {
                wel.dev.base.ctrl.ops->set_max_speed_cnts(&wel.dev.base.ctrl, val);
              } else {
                wel.vel_ref.mode = REF_MODE_MANUAL;
                wel.dev.base.ctrl.ops->set_target_speed_cnts(&wel.dev.base.ctrl, val);
              }
              break;
            case 0x02u:                                  // 0x02 -> set target_deg (滑块/手动直接接管)
              if (val > 36000.0f) val = 36000.0f;
              if (val < -36000.0f) val = -36000.0f;
              wel.ref.mode = REF_MODE_MANUAL;
              wel.target_deg = val;
              if (wel.dev.base.ctrl.mode == WHEEL_CTRL_MODE_POSITION) {
                wel.dev.base.ctrl.ops->set_target_deg(&wel.dev.base.ctrl, wel.target_deg);
              }
              break;
            case 0x03u:                                  // 0x03 -> ctrl reset
              if (val != 0.0f) {
                wel.ref.mode = REF_MODE_MANUAL;
                wel.vel_ref.mode = REF_MODE_MANUAL;
                wel.dev.base.ctrl.ops->reset(&wel.dev.base.ctrl);
                wel.target_deg = wel.dev.base.ctrl.target_deg;
              }
              break;
            case 0x04u:                                  // 0x04 -> reset angle & ctrl
              if (val != 0.0f) {
                wel.ref.mode = REF_MODE_MANUAL;
                wel.vel_ref.mode = REF_MODE_MANUAL;
                wel.dev.base.ops->reset_total_cnt(&wel.dev.base);
                wel.dev.base.ctrl.ops->reset(&wel.dev.base.ctrl);
                wel.target_deg = 0.0f;
              }
              break;
            case 0x0Fu:                                  // 0x0F -> reset all default params
              wel.ref.mode = REF_MODE_MANUAL;
              wel.ref.amp_deg = 180.0f;
              wel.ref.freq_hz = 0.5f;
              wel.ref.ramp_dps = 360.0f;
              wel.vel_ref.mode = REF_MODE_MANUAL;
              wel.vel_ref.amp_v_cnts = 4000.0f;
              wel.vel_ref.freq_hz = 0.5f;
              wel.vel_ref.ramp_acc_cnts_per_s2 = 4000.0f;
              wel.design = default_pid_design;
              wel.dev.base.ctrl.cfg = wel.dev.cfg.ctrl_cfg;
              wel.pid_v.cfg.mode = PID_MODE_POSITION;
              wel.pid_v.cfg.kd = 0.0f;
              wel.pid_v.cfg.i_limit = 0.0f;
              wel.pid_v.cfg.i_sep_threshold = 0.0f;
              wel.pid_v.cfg.deadband = 0.0f;
              wel.pid_v.cfg.d_filter_beta = 0.0f;
              wel.pid_v.cfg.du_max = 0.0f;
              wel.pid_v.cfg.d_on_measurement = false;
              wel.pid_v.cfg.anti_windup = true;
              wel.pid_x.cfg.mode = PID_MODE_POSITION;
              wel.pid_x.cfg.i_limit = 0.0f;
              wel.pid_x.cfg.i_sep_threshold = 0.0f;
              wel.pid_x.cfg.deadband = 1.0f;
              wel.pid_x.cfg.d_filter_beta = 0.0f;
              wel.pid_x.cfg.du_max = 0.0f;
              wel.pid_x.cfg.d_on_measurement = false;
              wel.pid_x.cfg.anti_windup = true;
              update_pid_design(true);
              wel.dev.base.ctrl.ops->reset(&wel.dev.base.ctrl);
              break;

            /* ---------- 0x10~0x1F: 模型极点配置 ---------- */
            case 0x10u:                                  // 0x10 -> set alpha_v_per_s
              if (val < 1.0f) val = 1.0f;
              if (val > 100.0f) val = 100.0f;
              wel.design.spec.alpha_v_per_s = val;
              break;
            case 0x11u:                                  // 0x11 -> set zeta
              if (val < 0.5f) val = 0.5f;
              if (val > 3.0f) val = 3.0f;
              wel.design.spec.zeta = val;
              break;
            case 0x12u:                                  // 0x12 -> set t_v_ms (ms, <= 0 自动计算)
              if (val <= 0.0f) {
                val = 0.0f;
              } else {
                if (val < 5.0f) val = 5.0f;
                if (val > 1000.0f) val = 1000.0f;
              }
              wel.design.spec.t_v_ms = val;
              break;

            /* ---------- 0x20~0x2F: 速度环 pid_v ---------- */
            case 0x20u:                                  // 0x20 -> pid_v.kp
              if (val < 0.0f) val = 0.0f;
              if (val > 0.05f) val = 0.05f;
              wel.pid_v.ops->set_gains(&wel.pid_v, val, wel.pid_v.cfg.ki, wel.pid_v.cfg.kd);
              break;
            case 0x21u:                                  // 0x21 -> pid_v.ki
              if (val < 0.0f) val = 0.0f;
              if (val > 0.5f) val = 0.5f;
              wel.pid_v.ops->set_gains(&wel.pid_v, wel.pid_v.cfg.kp, val, wel.pid_v.cfg.kd);
              break;
            case 0x22u:                                  // 0x22 -> pid_v.kd
              if (val < 0.0f) val = 0.0f;
              if (val > 0.01f) val = 0.01f;
              wel.pid_v.ops->set_gains(&wel.pid_v, wel.pid_v.cfg.kp, wel.pid_v.cfg.ki, val);
              break;
            case 0x23u:                                  // 0x23 -> pid_v.mode (0=POS, 1=INC)
              wel.pid_v.cfg.mode = (val >= 0.5f) ? PID_MODE_INCREMENTAL : PID_MODE_POSITION;
              wel.pid_v.ops->reset(&wel.pid_v);
              break;
            case 0x24u:                                  // 0x24 -> pid_v.i_limit
              if (val < 0.0f) val = 0.0f;
              if (val > 2.0f) val = 2.0f;
              wel.pid_v.cfg.i_limit = val;
              break;
            case 0x25u:                                  // 0x25 -> pid_v.i_sep_threshold
              if (val < 0.0f) val = 0.0f;
              if (val > 10000.0f) val = 10000.0f;
              wel.pid_v.cfg.i_sep_threshold = val;
              break;
            case 0x26u:                                  // 0x26 -> pid_v.deadband
              if (val < 0.0f) val = 0.0f;
              if (val > 500.0f) val = 500.0f;
              wel.pid_v.cfg.deadband = val;
              break;
            case 0x27u:                                  // 0x27 -> pid_v.d_filter_beta
              if (val < 0.0f) val = 0.0f;
              if (val > 0.99f) val = 0.99f;
              wel.pid_v.cfg.d_filter_beta = val;
              break;
            case 0x28u:                                  // 0x28 -> pid_v.du_max
              if (val < 0.0f) val = 0.0f;
              if (val > 2.0f) val = 2.0f;
              wel.pid_v.cfg.du_max = val;
              break;
            case 0x29u:                                  // 0x29 -> pid_v.d_on_measurement
              wel.pid_v.cfg.d_on_measurement = (val >= 0.5f);
              break;
            case 0x2Au:                                  // 0x2A -> pid_v.anti_windup
              wel.pid_v.cfg.anti_windup = (val >= 0.5f);
              break;

            /* ---------- 0x30~0x3F: 位置环 pid_x ---------- */
            case 0x30u:                                  // 0x30 -> pid_x.kp
              if (val < 0.0f) val = 0.0f;
              if (val > 100.0f) val = 100.0f;
              wel.pid_x.ops->set_gains(&wel.pid_x, val, wel.pid_x.cfg.ki, wel.pid_x.cfg.kd);
              break;
            case 0x31u:                                  // 0x31 -> pid_x.ki
              if (val < 0.0f) val = 0.0f;
              if (val > 50.0f) val = 50.0f;
              wel.pid_x.ops->set_gains(&wel.pid_x, wel.pid_x.cfg.kp, val, wel.pid_x.cfg.kd);
              break;
            case 0x32u:                                  // 0x32 -> pid_x.kd
              if (val < 0.0f) val = 0.0f;
              if (val > 10.0f) val = 10.0f;
              wel.pid_x.ops->set_gains(&wel.pid_x, wel.pid_x.cfg.kp, wel.pid_x.cfg.ki, val);
              break;
            case 0x33u:                                  // 0x33 -> pid_x.mode (0=POS, 1=INC)
              wel.pid_x.cfg.mode = (val >= 0.5f) ? PID_MODE_INCREMENTAL : PID_MODE_POSITION;
              wel.pid_x.ops->reset(&wel.pid_x);
              break;
            case 0x34u:                                  // 0x34 -> pid_x.i_limit
              if (val < 0.0f) val = 0.0f;
              if (val > 10000.0f) val = 10000.0f;
              wel.pid_x.cfg.i_limit = val;
              break;
            case 0x35u:                                  // 0x35 -> pid_x.i_sep_threshold
              if (val < 0.0f) val = 0.0f;
              if (val > 50000.0f) val = 50000.0f;
              wel.pid_x.cfg.i_sep_threshold = val;
              break;
            case 0x36u:                                  // 0x36 -> pid_x.deadband
              if (val < 0.0f) val = 0.0f;
              if (val > 100.0f) val = 100.0f;
              wel.pid_x.cfg.deadband = val;
              break;
            case 0x37u:                                  // 0x37 -> pid_x.d_filter_beta
              if (val < 0.0f) val = 0.0f;
              if (val > 0.99f) val = 0.99f;
              wel.pid_x.cfg.d_filter_beta = val;
              break;
            case 0x38u:                                  // 0x38 -> pid_x.du_max
              if (val < 0.0f) val = 0.0f;
              if (val > 10000.0f) val = 10000.0f;
              wel.pid_x.cfg.du_max = val;
              break;
            case 0x39u:                                  // 0x39 -> pid_x.d_on_measurement
              wel.pid_x.cfg.d_on_measurement = (val >= 0.5f);
              break;
            case 0x3Au:                                  // 0x3A -> pid_x.anti_windup
              wel.pid_x.cfg.anti_windup = (val >= 0.5f);
              break;

            /* ---------- 0x40~0x4F: 滤波 ---------- */
            case 0x40u:                                  // 0x40 -> set tar_filter_k
              if (val < 0.01f) val = 0.01f;
              if (val > 1.0f) val = 1.0f;
              wel.dev.base.ctrl.ops->set_tar_filter_k(&wel.dev.base.ctrl, val);
              break;
            case 0x41u:                                  // 0x41 -> set v_filter_k
              if (val < 0.05f) val = 0.05f;
              if (val > 1.0f) val = 1.0f;
              wel.dev.base.ctrl.ops->set_v_filter_k(&wel.dev.base.ctrl, val);
              break;
            case 0x42u:                                  // 0x42 -> set pos_vff_filter_k
              if (val < 0.05f) val = 0.05f;
              if (val > 1.0f) val = 1.0f;
              wel.dev.base.ctrl.cfg.pos_vff_filter_k = val;
              break;

            /* ---------- 0x50~0x5F: 前馈 ---------- */
            case 0x50u:                                  // 0x50 -> set deadzone_ff_duty
              if (val < 0.0f) val = 0.0f;
              if (val > 0.3f) val = 0.3f;
              wel.dev.base.ctrl.cfg.deadzone_ff_duty = val;
              break;
            case 0x51u:                                  // 0x51 -> set ff_ramp_speed_cnts
              if (val < 0.0f) val = 0.0f;
              if (val > 500.0f) val = 500.0f;
              wel.dev.base.ctrl.cfg.ff_ramp_speed_cnts = val;
              break;
            case 0x52u:                                  // 0x52 -> set vel_ff_duty_per_cnts
              if (val < 0.0f) val = 0.0f;
              if (val > 0.001f) val = 0.001f;
              wel.dev.base.ctrl.cfg.vel_ff_duty_per_cnts = val;
              break;
            case 0x53u:                                  // 0x53 -> set acc_ff_duty_per_cnts2
              if (val < 0.0f) val = 0.0f;
              if (val > 0.001f) val = 0.001f;
              wel.dev.base.ctrl.cfg.acc_ff_duty_per_cnts2 = val;
              break;
            case 0x54u:                                  // 0x54 -> set acc_ff_limit_duty
              if (val < 0.0f) val = 0.0f;
              if (val > 1.0f) val = 1.0f;
              wel.dev.base.ctrl.cfg.acc_ff_limit_duty = val;
              break;
            case 0x55u:                                  // 0x55 -> set pos_vff_k
              if (val < 0.0f) val = 0.0f;
              if (val > 2.0f) val = 2.0f;
              wel.dev.base.ctrl.cfg.pos_vff_k = val;
              break;
            case 0x56u:                                  // 0x56 -> set pos_vff_limit_cnts (cnt/s)
              if (val < 0.0f) val = 0.0f;
              if (val > 10000.0f) val = 10000.0f;
              wel.dev.base.ctrl.cfg.pos_vff_limit_cnts = val;
              break;

            /* ---------- 0x60~0x6F: 位置跟随信号源 ---------- */
            case 0x60u: // 0x60 -> ref_mode (0=MANUAL, 1=RAMP, 2=SINE)
              if (val < 0.5f) {
                pos_ref_gen_set_mode(REF_MODE_MANUAL);
              } else if (val < 1.5f) {
                pos_ref_gen_set_mode(REF_MODE_RAMP);
              } else {
                pos_ref_gen_set_mode(REF_MODE_SINE);
              }
              break;
            case 0x61u: // 0x61 -> ref amp_deg
              if (val < 5.0f) val = 5.0f;
              if (val > 3600.0f) val = 3600.0f;
              wel.ref.amp_deg = val;
              break;
            case 0x62u: // 0x62 -> ref sine freq_hz
              if (val < 0.05f) val = 0.05f;
              if (val > 5.0f) val = 5.0f;
              wel.ref.freq_hz = val;
              break;
            case 0x63u:                                  // 0x63 -> ref ramp_dps (deg/s)
              if (val < 10.0f) val = 10.0f;
              if (val > 1000.0f) val = 1000.0f;
              wel.ref.ramp_dps = val;
              break;

            /* ---------- 0x70~0x7F: 速度跟随信号源 ---------- */
            case 0x70u:                                  // 0x70 -> vel_ref_mode (0=MANUAL, 1=RAMP, 2=SINE)
              if (val < 0.5f) {
                vel_ref_gen_set_mode(REF_MODE_MANUAL);
              } else if (val < 1.5f) {
                vel_ref_gen_set_mode(REF_MODE_RAMP);
              } else {
                vel_ref_gen_set_mode(REF_MODE_SINE);
              }
              break;
            case 0x71u:                                  // 0x71 -> vel_ref amp_v_cnts (cnt/s)
              if (val < 100.0f) val = 100.0f;
              if (val > 9000.0f) val = 9000.0f;
              wel.vel_ref.amp_v_cnts = val;
              break;
            case 0x72u:                                  // 0x72 -> vel_ref sine freq_hz
              if (val < 0.05f) val = 0.05f;
              if (val > 5.0f) val = 5.0f;
              wel.vel_ref.freq_hz = val;
              break;
            case 0x73u:                                  // 0x73 -> vel_ref ramp_acc_cnts_per_s2 (cnt/s^2)
              if (val < 100.0f) val = 100.0f;
              if (val > 50000.0f) val = 50000.0f;
              wel.vel_ref.ramp_acc_cnts_per_s2 = val;
              break;

            default:
              break;
          }
        }
        idx = 0;
      } else {
        // 帧尾不对，尝试在已收字节中重新对齐下一个 0xAA
        uint8_t next = 1u;
        while (next < 7u && frame[next] != 0xAAu) {
          next++;
        }
        idx = (uint8_t)(7u - next);
        if (idx > 0u) {
          memmove(frame, &frame[next], idx);
        }
      }
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_CAN_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  init_devs();

  // Mode Select
  cal.is_enabled = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET);
  wel.use_dual_loop = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET);
  if (cal.is_enabled) {
    wel.dev.base.ops->set_duty_signed(&wel.dev.base, cal.datas[0].duty);
  } else {
    if (wel.use_dual_loop) {
      wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_POSITION);
      wel.dev.base.ctrl.ops->set_max_speed_cnts(&wel.dev.base.ctrl, wel.target_v_cnts);
      wel.dev.base.ctrl.ops->set_target_deg(&wel.dev.base.ctrl, wel.target_deg);
    } else {
      wel.dev.base.ctrl.ops->set_mode(&wel.dev.base.ctrl, WHEEL_CTRL_MODE_SPEED);
      wel.dev.base.ctrl.ops->set_target_speed_cnts(&wel.dev.base.ctrl, wel.target_v_cnts);
    }
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (pid_ctrl_flag) {
      pid_ctrl_flag = false;
      if (cal.is_enabled) {
        // 1. 采样编码器并把当前速度同步发给 VOFA+
        wel.dev.base.ops->update(&wel.dev.base);
        int32_t speed_cnts = wel.dev.base.ops->get_speed_cnts(&wel.dev.base);
        float cur_duty = (cal.cnt < CAL_STEPS) ? cal.datas[cal.cnt].duty : 0.0f;
        float wave[2] = {cur_duty * 1000.0f, (float)speed_cnts};
        comm.jf.ops->send(&comm.jf, wave, 2);

        if (cal.cnt >= CAL_STEPS) {
          wel.dev.base.ops->set_duty_signed(&wel.dev.base, 0.0f);
          continue;
        }

        // 2. 把这一段每 5ms 的速度存进 speed_log_cnts，供段末回算
        cal.speed_log_cnts[cal.tick_cnt] = speed_cnts;
        cal.tick_cnt++;

        if (cal.tick_cnt >= CAL_STEP_TICKS) {
          // 3. 计算 steady_speed (v_inf)：取本段最后 20 个点(最后 100ms)求平均
          int64_t sum_cnts = 0;
          for (uint32_t i = CAL_STEP_TICKS - 20u; i < CAL_STEP_TICKS; i++) {
            sum_cnts += cal.speed_log_cnts[i];
          }
          int32_t v_ss_cnts = (int32_t)(sum_cnts / 20);
          cal.datas[cal.cnt].steady_speed = v_ss_cnts;

          // 4. 回扫 speed_log_cnts，求 t50 / t632 / t90 (ms) 及两点法 tau / td
          float dv_cnts = (float)(v_ss_cnts - cal.step_v0_cnts);
          float target_50_cnts  = (float)cal.step_v0_cnts + 0.500f * dv_cnts;
          float target_632_cnts = (float)cal.step_v0_cnts + 0.632f * dv_cnts;
          float target_90_cnts  = (float)cal.step_v0_cnts + 0.900f * dv_cnts;
          int32_t t50_ms = -1;
          int32_t t632_ms = -1;
          int32_t t90_ms = -1;
          for (uint32_t i = 0; i < CAL_STEP_TICKS; i++) {
            float v_cnts = (float)cal.speed_log_cnts[i];
            int32_t t_ms = (int32_t)((i + 1u) * wel.enc.cfg.sample_period_ms);
            if (t50_ms < 0 && ((dv_cnts >= 0.0f && v_cnts >= target_50_cnts) || (dv_cnts < 0.0f && v_cnts <= target_50_cnts))) {
              t50_ms = t_ms;
            }
            if (t632_ms < 0 && ((dv_cnts >= 0.0f && v_cnts >= target_632_cnts) || (dv_cnts < 0.0f && v_cnts <= target_632_cnts))) {
              t632_ms = t_ms;
            }
            if (t90_ms < 0 && ((dv_cnts >= 0.0f && v_cnts >= target_90_cnts) || (dv_cnts < 0.0f && v_cnts <= target_90_cnts))) {
              t90_ms = t_ms;
              break;
            }
          }
          cal.datas[cal.cnt].t50_ms = t50_ms;
          cal.datas[cal.cnt].t632_ms = t632_ms;
          cal.datas[cal.cnt].t90_ms = t90_ms;
          if (t50_ms > 0 && t90_ms > t50_ms) {
            // tau = (t90 - t50) / ln(5), td = t50 - ln(2) * tau
            float tau_2pt = (float)(t90_ms - t50_ms) / 1.6094379f;
            cal.datas[cal.cnt].tau_2pt_ms = tau_2pt;
            cal.datas[cal.cnt].td_ms = (float)t50_ms - 0.6931472f * tau_2pt;
          } else {
            cal.datas[cal.cnt].tau_2pt_ms = -1.0f;
            cal.datas[cal.cnt].td_ms = 0.0f;
          }

          // 5. 保存当前稳态速度作为下一段的初速度 step_v0_cnts，并切换下一段占空比
          cal.step_v0_cnts = v_ss_cnts;
          cal.tick_cnt = 0;
          cal.cnt++;
          if (cal.cnt < CAL_STEPS) {
            wel.dev.base.ops->set_duty_signed(&wel.dev.base, cal.datas[cal.cnt].duty);
          } else {
            wel.dev.base.ops->set_duty_signed(&wel.dev.base, 0.0f);
          }
        }
      } else {
        poll_rtt_cmd();
        update_pid_design(false);
        update_ref_gen();
        wel.dev.base.ctrl.ops->step(&wel.dev.base.ctrl);
        comm.jf.ops->send(&comm.jf, (const float[]){
          wel.dev.base.ctrl.v_ref_cnts,
          wel.dev.base.ctrl.actual_v_cnts,
          wel.dev.base.ctrl.vel_ctrl->err,
          (wel.dev.base.ctrl.mode == WHEEL_CTRL_MODE_POSITION) ? wel.dev.base.ctrl.target_deg_smooth : 0.0f,
          wel.dev.base.ctrl.actual_deg,
          wel.dev.base.ctrl.angle_err_deg,
          wel.design.spec.alpha_v_per_s,
          wel.design.spec.t_v_ms,
          wel.design.spec.zeta,
          wel.dev.cfg.ctrl_cfg.deadzone_ff_duty,
          wel.dev.cfg.ctrl_cfg.vel_ff_duty_per_cnts,
          wel.dev.cfg.ctrl_cfg.acc_ff_duty_per_cnts2,
          wel.dev.cfg.ctrl_cfg.pos_vff_k,
        }, 13);
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM4) {
    pid_ctrl_flag = true;
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
