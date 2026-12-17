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
#define CTRL_PERIOD_MS  5u
#define MOTOR_C         1.011149e-04f
#define MOTOR_TAU       0.0926f
#define MOTOR_M         (MOTOR_C * MOTOR_TAU)
#define MOTOR_D         0.012014f

#define CAL_STEPS       5u
#define CAL_STEP_TICKS  500u  // 每段 2.5s (500 * 5ms)

typedef struct _pid_tuning_t {
  float alpha_v;
  float zeta;
  float t_v;
} pid_tuning_t;

typedef struct _wheel_unit_t {
  pwm_dev_t pwm;
  encoder_dev_t enc;
  pid_dev_t pid_v;
  pid_dev_t pid_x;
  wheel_tb6612_t dev;

  bool use_dual_loop;   // PA1: H -> 双环, L -> 单速度环
  float target_v;
  float target_deg;
  pid_tuning_t tuning;
} wheel_unit_t;

typedef struct _comm_unit_t {
  rtt_dev_t rtt;
  justfloat_comm_t jf;
} comm_unit_t;

typedef struct _cal_data_t {
  float power;
  int32_t wentai_speed;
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
  int32_t step_v0;
  int32_t speed_log[CAL_STEP_TICKS];
  cal_data_t datas[CAL_STEPS];
} cal_ctx_t;

static const pid_tuning_t default_pid_tuning = {
  .alpha_v = 33.0f,
  .zeta    = 1.2f,
  .t_v     = 0.014f,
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
static void apply_pid_model(void) {
  float kpv = 2.0f * wel.tuning.zeta * MOTOR_M * wel.tuning.alpha_v - MOTOR_C;
  if (kpv < 0.0f) {
    kpv = 0.0f;
  }
  float kiv = MOTOR_M * wel.tuning.alpha_v * wel.tuning.alpha_v;
  float kpx = (wel.tuning.t_v > 0.001f) ? (1.0f / (4.0f * wel.tuning.t_v)) : 0.0f;

  wel.pid_v.ops->set_gains(&wel.pid_v, kpv, kiv, 0.0f);
  wel.pid_x.ops->set_gains(&wel.pid_x, kpx, 0.0f, 0.0f);
}

static void init_devs(void) {
  static const pid_cfg_t pid_cfg_v = {
    .mode        = PID_MODE_INCREMENTAL,
    .dt          = (float)CTRL_PERIOD_MS * 1e-3f,
    .out_min     = -1.0f,
    .out_max     =  1.0f,
    .anti_windup = true,
  };

  static const pid_cfg_t pid_cfg_x = {
    .mode        = PID_MODE_POSITION,
    .dt          = (float)CTRL_PERIOD_MS * 1e-3f,
    .out_min     = -4000.0f,
    .out_max     =  4000.0f,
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
    .vel_ctrl = &wel.pid_v.base,
    .pos_ctrl = &wel.pid_x.base,
    .ctrl_cfg = {
      .dt            = (float)CTRL_PERIOD_MS * 1e-3f,
      .vel_ff_k      = MOTOR_C,
      .acc_ff_k      = MOTOR_M,
      .acc_ff_limit  = 0.3f,
      .deadzone_ff   = MOTOR_D,
      .ff_ramp_speed = 50.0f,
      .tar_filter_k  = 0.65f,
      .v_filter_k    = 0.36f,
    },
  };

  static const rtt_cfg_t rtt_cfg = {
    .channel = 0u,
  };

  static const justfloat_comm_cfg_t jf_cfg = {
    .comm = &comm.rtt.base,
  };

  static const float cal_powers[CAL_STEPS] = {1.0f, 0.2f, 0.8f, 0.5f, 1.0f};
  for (uint32_t i = 0; i < CAL_STEPS; i++) {
    cal.datas[i].power = cal_powers[i];
  }

  wel.target_v = 4000.0f;
  wel.tuning = default_pid_tuning;

  Dev_PID_Init(&wel.pid_v, "pid_v", &pid_cfg_v);
  Dev_PID_Init(&wel.pid_x, "pid_x", &pid_cfg_x);
  Dev_PWM_Init(&wel.pwm, "wel_pwm", &wel_pwm_cfg);
  Dev_Encoder_Init(&wel.enc, "wel_enc", &wel_enc_cfg);
  Dev_Wheel_TB6612_Init(&wel.dev, "main_wel", &wel_cfg);
  Dev_RTT_Init(&comm.rtt, "rtt_jf", &rtt_cfg);
  Dev_JustFloat_Comm_Init(&comm.jf, "vofa", &jf_cfg);

  apply_pid_model();

  HAL_TIM_Base_Start_IT(&htim4);
}

// 7B HEX 帧: [0xAA] [cmd_id] [float 4B 小端] [0x55]
// cmd_id: 0x01=target_v, 0x02=alpha_v, 0x03=zeta, 0x04=t_v, 0x05=tar_filter_k, 0x06=v_filter_k, 0x07=target_deg, 0x0A=reset_params
static void poll_rtt_cmd(void) {
  static uint8_t frame[7];
  static uint8_t idx = 0;

  uint8_t buf[128];
  bool gains_dirty = false;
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
            case 0x01u:                                  // 0x01 -> set target_v
              if (val > 10000.0f) val = 10000.0f;
              if (val < -10000.0f) val = -10000.0f;
              wel.target_v = val;
              if (wel.dev.base.ctrl_state.mode == WHEEL_CTRL_MODE_POSITION) {
                wel.dev.base.ctrl->set_max_speed(&wel.dev.base, val);
              } else {
                wel.dev.base.ctrl->set_target_speed(&wel.dev.base, val);
              }
              break;
            case 0x02u:                                   // 0x02 -> set alpha_v
              if (val < 1.0f) val = 1.0f;
              if (val > 100.0f) val = 100.0f;
              wel.tuning.alpha_v = val;
              gains_dirty = true;
              break;
            case 0x03u:                                      // 0x03 -> set zeta
              if (val < 0.5f) val = 0.5f;
              if (val > 3.0f) val = 3.0f;
              wel.tuning.zeta = val;
              gains_dirty = true;
              break;
            case 0x04u:                                       // 0x04 -> set t_v
              if (val < 0.01f) val = 0.01f;
              if (val > 1.0f) val = 1.0f;
              wel.tuning.t_v = val;
              gains_dirty = true;
              break;
            case 0x05u:                              // 0x05 -> set tar_filter_k
              if (val < 0.01f) val = 0.01f;
              if (val > 1.0f) val = 1.0f;
              wel.dev.base.ctrl->set_tar_filter_k(&wel.dev.base, val);
              break;
            case 0x06u:                                // 0x06 -> set v_filter_k
              if (val < 0.05f) val = 0.05f;
              if (val > 1.0f) val = 1.0f;
              wel.dev.base.ctrl->set_v_filter_k(&wel.dev.base, val);
              break;
            case 0x07u:                                // 0x07 -> set target_deg
              if (val > 36000.0f) val = 36000.0f;
              if (val < -36000.0f) val = -36000.0f;
              wel.target_deg = val;
              if (wel.dev.base.ctrl_state.mode == WHEEL_CTRL_MODE_POSITION) {
                wel.dev.base.ctrl->set_target_deg(&wel.dev.base, wel.target_deg);
              }
              break;
            case 0x0Au:                                  // 0x0A -> reset_params
              wel.tuning = default_pid_tuning;
              gains_dirty = true;
              wel.dev.base.ctrl->set_tar_filter_k(&wel.dev.base, wel.dev.cfg.ctrl_cfg.tar_filter_k);
              wel.dev.base.ctrl->set_v_filter_k(&wel.dev.base, wel.dev.cfg.ctrl_cfg.v_filter_k);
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

  if (gains_dirty) {
    apply_pid_model();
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
    wel.dev.base.ops->set_power(&wel.dev.base, cal.datas[0].power);
  } else {
    if (wel.use_dual_loop) {
      wel.dev.base.ctrl->set_mode(&wel.dev.base, WHEEL_CTRL_MODE_POSITION);
      wel.dev.base.ctrl->set_max_speed(&wel.dev.base, wel.target_v);
      wel.dev.base.ctrl->set_target_deg(&wel.dev.base, wel.target_deg);
    } else {
      wel.dev.base.ctrl->set_mode(&wel.dev.base, WHEEL_CTRL_MODE_SPEED);
      wel.dev.base.ctrl->set_target_speed(&wel.dev.base, wel.target_v);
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
        int32_t speed = wel.dev.base.ops->get_speed(&wel.dev.base);
        float cur_pwr = (cal.cnt < CAL_STEPS) ? cal.datas[cal.cnt].power : 0.0f;
        float wave[2] = {cur_pwr * 1000.0f, (float)speed};
        comm.jf.ops->send(&comm.jf, wave, 2);

        if (cal.cnt >= CAL_STEPS) {
          wel.dev.base.ops->set_power(&wel.dev.base, 0.0f);
          continue;
        }

        // 2. 把这一段每 5ms 的速度存进 speed_log，供段末回算
        cal.speed_log[cal.tick_cnt] = speed;
        cal.tick_cnt++;

        if (cal.tick_cnt >= CAL_STEP_TICKS) {
          // 3. 计算 wentai_speed (v_inf)：取本段最后 20 个点(最后 100ms)求平均
          int64_t sum = 0;
          for (uint32_t i = CAL_STEP_TICKS - 20u; i < CAL_STEP_TICKS; i++) {
            sum += cal.speed_log[i];
          }
          int32_t v_ss = (int32_t)(sum / 20);
          cal.datas[cal.cnt].wentai_speed = v_ss;

          // 4. 回扫 speed_log，求 t50 / t632 / t90 (ms) 及两点法 tau / td
          float dv = (float)(v_ss - cal.step_v0);
          float target_50  = (float)cal.step_v0 + 0.500f * dv;
          float target_632 = (float)cal.step_v0 + 0.632f * dv;
          float target_90  = (float)cal.step_v0 + 0.900f * dv;
          int32_t t50_ms = -1;
          int32_t t632_ms = -1;
          int32_t t90_ms = -1;
          for (uint32_t i = 0; i < CAL_STEP_TICKS; i++) {
            float v = (float)cal.speed_log[i];
            int32_t t_ms = (int32_t)((i + 1u) * wel.enc.cfg.sample_period_ms);
            if (t50_ms < 0 && ((dv >= 0.0f && v >= target_50) || (dv < 0.0f && v <= target_50))) {
              t50_ms = t_ms;
            }
            if (t632_ms < 0 && ((dv >= 0.0f && v >= target_632) || (dv < 0.0f && v <= target_632))) {
              t632_ms = t_ms;
            }
            if (t90_ms < 0 && ((dv >= 0.0f && v >= target_90) || (dv < 0.0f && v <= target_90))) {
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

          // 5. 保存当前稳态速度作为下一段的初速度 step_v0，并切换下一段功率
          cal.step_v0 = v_ss;
          cal.tick_cnt = 0;
          cal.cnt++;
          if (cal.cnt < CAL_STEPS) {
            wel.dev.base.ops->set_power(&wel.dev.base, cal.datas[cal.cnt].power);
          } else {
            wel.dev.base.ops->set_power(&wel.dev.base, 0.0f);
          }
        }
      } else {
        poll_rtt_cmd();
        wel.dev.base.ctrl->step(&wel.dev.base);
        comm.jf.ops->send(&comm.jf, (const float[]){
          wel.dev.base.ctrl_state.v_ref,
          wel.dev.base.ctrl_state.actual_v,
          wel.dev.base.ctrl_state.vel_ctrl->err,
          (wel.dev.base.ctrl_state.mode == WHEEL_CTRL_MODE_POSITION) ? wel.dev.base.ctrl_state.target_deg_smooth : 0.0f,
          wel.dev.base.ctrl_state.actual_deg,
          wel.dev.base.ctrl_state.angle_err
        }, 6);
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
