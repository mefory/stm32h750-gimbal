/**
 * @file    stepper.c
 * @brief   步进电机驱动实现 - S型加减速控制
 * @details 实现基于TIM3/TIM4更新事件的非阻塞步进电机控制
 *          - 支持2轴独立控制（Pan/Tilt）
 *          - S型速度曲线平滑加减速
 *          - 中断频率等于实际步频，空闲时无步进调度中断
 *          - 硬件PWM单脉冲模式生成Step信号（PC6=TIM3_CH1, PD14=TIM4_CH3）
 */

#include "stepper.h"

/* ==================== 基础控制函数 ==================== */

/**
 * @brief  初始化步进电机GPIO状态
 * @note   默认禁用电机（EN置高），所有引脚置低
 */
void Stepper_Init(Stepper_t *stepper) {
  // 默认禁用驱动器（TMC2208的EN引脚为低电平有效）
  if (stepper->EnPort != NULL) {
    HAL_GPIO_WritePin(stepper->EnPort, stepper->EnPin, GPIO_PIN_SET);
  }

  // 方向信号初始化为低电平（Step由PWM控制，无需初始化）
  HAL_GPIO_WritePin(stepper->DirPort, stepper->DirPin, GPIO_PIN_RESET);
}

/**
 * @brief  使能或禁用步进电机驱动
 */
void Stepper_Enable(Stepper_t *stepper, uint8_t enable) {
  if (stepper->EnPort == NULL)
    return;

  // TMC2208: EN低电平有效
  if (enable) {
    HAL_GPIO_WritePin(stepper->EnPort, stepper->EnPin, GPIO_PIN_RESET);
  } else {
    HAL_GPIO_WritePin(stepper->EnPort, stepper->EnPin, GPIO_PIN_SET);
  }
}

/**
 * @brief  设置步进电机细分（TMC2209 MS1/MS2 引脚电平）
 * @param  stepper: 步进电机配置结构体指针
 * @param  ms1: MS1 引脚电平 (0 或 1)
 * @param  ms2: MS2 引脚电平 (0 或 1)
 * @note   引脚电平与细分对应关系见 stepper.h 的函数声明注释
 * @note   NULL Port 自动跳过，兼容未接 MS 引脚的驱动器
 */
void Stepper_SetMicrostep(Stepper_t *stepper, uint8_t ms1, uint8_t ms2) {
  if (stepper == NULL)
    return;

  if (stepper->Ms1Port != NULL) {
    HAL_GPIO_WritePin(stepper->Ms1Port, stepper->Ms1Pin,
                      ms1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  if (stepper->Ms2Port != NULL) {
    HAL_GPIO_WritePin(stepper->Ms2Port, stepper->Ms2Pin,
                      ms2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}

/* ==================== 非阻塞异步驱动 ==================== */

typedef struct {
  Stepper_t *volatile cfg;
  volatile uint32_t remaining;
  volatile uint32_t nextDelayUs;
  volatile uint8_t velocity_mode;
  volatile uint8_t timer_active;
  volatile uint8_t stop_requested;
  volatile uint8_t dir;
  uint8_t appliedDir;
  uint8_t dirValid;
  uint32_t stepIndex;
  uint32_t totalSteps;
  uint8_t use_scurve;
  uint32_t customDelayUs;
  float freq_start_cache;
  float freq_target_cache;
} StepperState_t;

static StepperState_t ss_pan = {0};
static StepperState_t ss_tilt = {0};

static StepperState_t *Stepper_FindSlotByTimer(TIM_TypeDef *instance) {
  if (instance == TIM3)
    return &ss_pan;
  if (instance == TIM4)
    return &ss_tilt;
  return NULL;
}

static StepperState_t *Stepper_FindSlot(Stepper_t *stepper) {
  if (stepper == NULL || stepper->htim == NULL)
    return NULL;
  return Stepper_FindSlotByTimer(stepper->htim->Instance);
}

static uint32_t Stepper_ClampPeriodUs(uint32_t periodUs) {
  if (periodUs < STEPPER_MIN_PERIOD_US)
    return STEPPER_MIN_PERIOD_US;
  if (periodUs > STEPPER_MAX_PERIOD_US)
    return STEPPER_MAX_PERIOD_US;
  return periodUs;
}

static uint32_t Stepper_CalculatePositionPeriod(StepperState_t *s) {
  uint32_t periodUs;
  if (s->use_scurve) {
    periodUs = SCurve_CalculateDelay_Fast(
        s->stepIndex, s->totalSteps, s->cfg->AccelSteps,
        s->freq_start_cache, s->freq_target_cache);
  } else if (s->customDelayUs > 0) {
    periodUs = s->customDelayUs;
  } else {
    periodUs = s->cfg->MaxSpeedDelay;
  }
  return Stepper_ClampPeriodUs(periodUs);
}

static void Stepper_ApplyDirection(StepperState_t *s) {
  uint8_t outputDir = (uint8_t)(s->dir ^ s->cfg->ReverseDir);
  if (s->dirValid && s->appliedDir == outputDir)
    return;

  HAL_GPIO_WritePin(s->cfg->DirPort, s->cfg->DirPin,
                    outputDir ? GPIO_PIN_SET : GPIO_PIN_RESET);
  s->appliedDir = outputDir;
  s->dirValid = 1;
}

static void Stepper_StartPulse(StepperState_t *s, uint32_t periodUs) {
  TIM_HandleTypeDef *htim = s->cfg->htim;
  periodUs = Stepper_ClampPeriodUs(periodUs);

  Stepper_ApplyDirection(s);
  __HAL_TIM_DISABLE(htim);
  __HAL_TIM_SET_AUTORELOAD(htim, periodUs - 1U);
  __HAL_TIM_SET_COMPARE(htim, s->cfg->TimChannel,
                        periodUs - STEPPER_PULSE_WIDTH_US);
  __HAL_TIM_SET_COUNTER(htim, 0U);
  __HAL_TIM_CLEAR_IT(htim, TIM_IT_UPDATE);
  __HAL_TIM_ENABLE_IT(htim, TIM_IT_UPDATE);
  s->timer_active = 1U;
  __DSB();
  __HAL_TIM_ENABLE(htim);
}

static uint8_t Stepper_PulseIsHigh(const StepperState_t *s) {
  if (s->cfg == NULL || !s->timer_active ||
      (s->cfg->htim->Instance->CR1 & TIM_CR1_CEN) == 0U) {
    return 0U;
  }

  uint32_t compare =
      __HAL_TIM_GET_COMPARE(s->cfg->htim, s->cfg->TimChannel);
  return (s->cfg->htim->Instance->CNT >= compare) ? 1U : 0U;
}

static void Stepper_CancelTimer(StepperState_t *s, TIM_HandleTypeDef *htim) {
  __HAL_TIM_DISABLE(htim);
  __HAL_TIM_DISABLE_IT(htim, TIM_IT_UPDATE);
  __HAL_TIM_CLEAR_IT(htim, TIM_IT_UPDATE);
  s->timer_active = 0;
}

static void Stepper_FinalizeStop(StepperState_t *s,
                                 TIM_HandleTypeDef *htim) {
  Stepper_CancelTimer(s, htim);
  s->velocity_mode = 0;
  s->stop_requested = 0;
  s->remaining = 0;
  s->cfg = NULL;
}

static void Stepper_RequestStop(StepperState_t *s, TIM_HandleTypeDef *htim) {
  if (Stepper_PulseIsHigh(s)) {
    s->stop_requested = 1U;
    return;
  }

  if (s->timer_active &&
      (htim->Instance->CR1 & TIM_CR1_CEN) == 0U &&
      __HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) != RESET &&
      !s->velocity_mode && s->remaining > 0U) {
    s->remaining--;
    s->stepIndex++;
  }
  Stepper_FinalizeStop(s, htim);
}

int Stepper_MoveAsync(Stepper_t *stepper, uint8_t dir, uint32_t steps,
                      uint8_t use_scurve, uint32_t fixed_delay_us) {
  StepperState_t *s = Stepper_FindSlot(stepper);
  if (s == NULL || steps == 0U)
    return -1;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (s->cfg != NULL || s->timer_active) {
    if (!primask)
      __enable_irq();
    return -1;
  }

  s->cfg = stepper;
  s->remaining = steps;
  s->dir = dir ? 1U : 0U;
  s->stepIndex = 0;
  s->totalSteps = steps;
  s->use_scurve = use_scurve ? 1U : 0U;
  s->customDelayUs = fixed_delay_us;
  s->velocity_mode = 0;
  s->stop_requested = 0;

  s->freq_start_cache = (stepper->MaxSpeedDelay > 0U)
                            ? (1000000.0f / (float)stepper->MaxSpeedDelay)
                            : 1000.0f;
  s->freq_target_cache = (stepper->MinSpeedDelay > 0U)
                             ? (1000000.0f / (float)stepper->MinSpeedDelay)
                             : 10000.0f;

  Stepper_StartPulse(s, Stepper_CalculatePositionPeriod(s));

  if (!primask)
    __enable_irq();
  return 0;
}

void Stepper_TimerIRQHandler(TIM_HandleTypeDef *htim) {
  if (htim == NULL || __HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) == RESET ||
      __HAL_TIM_GET_IT_SOURCE(htim, TIM_IT_UPDATE) == RESET) {
    return;
  }

  __HAL_TIM_CLEAR_IT(htim, TIM_IT_UPDATE);
  StepperState_t *s = Stepper_FindSlotByTimer(htim->Instance);
  if (s == NULL || s->cfg == NULL) {
    __HAL_TIM_DISABLE_IT(htim, TIM_IT_UPDATE);
    if (s != NULL)
      s->timer_active = 0;
    return;
  }

  s->timer_active = 0;
  if (!s->velocity_mode && s->remaining > 0U) {
    s->remaining--;
    s->stepIndex++;
  }

  if (s->stop_requested) {
    Stepper_FinalizeStop(s, htim);
    return;
  }

  if (s->velocity_mode) {
    Stepper_StartPulse(s, s->nextDelayUs);
    return;
  }

  if (s->remaining > 0U) {
    Stepper_StartPulse(s, Stepper_CalculatePositionPeriod(s));
    return;
  }

  Stepper_FinalizeStop(s, htim);
}

int Stepper_IsBusy(Stepper_t *stepper) {
  StepperState_t *s = Stepper_FindSlot(stepper);
  if (s == NULL)
    return 0;
  return (s->cfg == stepper || s->timer_active) ? 1 : 0;
}

void Stepper_Stop(Stepper_t *stepper, uint32_t *remainingSteps, uint8_t *dir) {
  StepperState_t *s = Stepper_FindSlot(stepper);
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (s != NULL && s->cfg == stepper) {
    if (remainingSteps) {
      uint32_t remaining = s->remaining;
      uint8_t pulseWillComplete =
          Stepper_PulseIsHigh(s) ||
          (s->timer_active &&
           (stepper->htim->Instance->CR1 & TIM_CR1_CEN) == 0U &&
           __HAL_TIM_GET_FLAG(stepper->htim, TIM_FLAG_UPDATE) != RESET);
      if (!s->velocity_mode && pulseWillComplete && remaining > 0U)
        remaining--;
      *remainingSteps = remaining;
    }
    if (dir)
      *dir = s->dir;
    Stepper_RequestStop(s, stepper->htim);
  } else {
    if (remainingSteps)
      *remainingSteps = 0;
    if (dir)
      *dir = 0;
  }

  if (!primask)
    __enable_irq();
}

int Stepper_SetVelocity(Stepper_t *stepper, uint8_t dir, uint32_t delay_us) {
  StepperState_t *s = Stepper_FindSlot(stepper);
  if (s == NULL)
    return -1;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if ((s->cfg != NULL && !s->velocity_mode) ||
      (s->cfg == NULL && s->timer_active)) {
    if (!primask)
      __enable_irq();
    return -1;
  }

  uint8_t newDir = dir ? 1U : 0U;
  uint8_t directionChanged = (s->velocity_mode && s->dir != newDir) ? 1U : 0U;
  s->dir = newDir;
  s->nextDelayUs = Stepper_ClampPeriodUs(delay_us);

  if (!s->velocity_mode) {
    s->cfg = stepper;
    s->velocity_mode = 1;
    s->stop_requested = 0;
    s->remaining = 0;
    Stepper_StartPulse(s, s->nextDelayUs);
  } else if (directionChanged && !Stepper_PulseIsHigh(s)) {
    Stepper_CancelTimer(s, stepper->htim);
    Stepper_StartPulse(s, s->nextDelayUs);
  }

  if (!primask)
    __enable_irq();
  return 0;
}

void Stepper_StopVelocity(Stepper_t *stepper) {
  StepperState_t *s = Stepper_FindSlot(stepper);
  if (s == NULL)
    return;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (s->cfg == stepper && s->velocity_mode)
    Stepper_RequestStop(s, stepper->htim);
  if (!primask)
    __enable_irq();
}

int Stepper_IsVelocityMode(Stepper_t *stepper) {
  StepperState_t *s = Stepper_FindSlot(stepper);
  if (s == NULL)
    return 0;
  return (s->cfg == stepper && s->velocity_mode) ? 1 : 0;
}
