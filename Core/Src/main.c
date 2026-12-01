/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dwt_delay.h"
#include "gimbal.h"
#include "imu_adapter.h"
#include "jy901s.h"
#include "logger.h"
#include "oled.h"
#include "shell.h"
#include "trace_logger.h"
#include "vision_uart.h"
#include "visual_servo.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/**
 * @file    main.c
 * @brief   STM32H750两轴云台主程序
 * @details 系统功能：
 *          - Pan/Tilt两轴步进电机S曲线控制
 *          - IMU姿态数据采集（支持ICM42688/JY901S）
 *          - UART命令行交互
 *          - OLED状态显示
 */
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

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;
TIM_HandleTypeDef htim3;         // PWM单脉冲 - Pan Step (PC6)
TIM_HandleTypeDef htim4;         // PWM单脉冲 - Tilt Step (PD14)
I2C_HandleTypeDef hi2c2;         // JY901S IMU
I2C_HandleTypeDef hi2c4;         // OLED 显示屏
DMA_HandleTypeDef hdma_i2c2_rx;  // JY901S DMA
UART_HandleTypeDef huart4;       // Vision UART4
DMA_HandleTypeDef hdma_uart4_rx; // Vision UART4 DMA RX
DMA_HandleTypeDef hdma_uart4_tx; // Vision UART4 DMA TX (0xC0/0xC1 feedback)
IWDG_HandleTypeDef hiwdg;        // 独立看门狗

/* USER CODE BEGIN PV */
Gimbal_t myGimbal;          ///< 云台控制实例
uint32_t last_imu_time = 0; ///< 上次IMU更新时间
uint32_t last_vs_time = 0;  ///< 上次视觉伺服控制环更新时间
uint32_t last_oled_time = 0; ///< 上次OLED状态更新时间
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MX_TIM3_Init(void);  // PWM单脉冲 - Pan
static void MX_TIM4_Init(void);  // PWM单脉冲 - Tilt
static void MX_I2C2_Init(void);  // JY901S IMU
static void MX_I2C4_Init(void);  // OLED
static void MX_UART4_Init(void); // Vision UART4
static void MX_IWDG_Init(void);  // 独立看门狗
static void AimMode_ProcessButton(uint32_t now);
static void AimMode_ProcessTx(uint32_t now);
static void AimMode_RequestTx(void);
static void LapProgress_Reset(void);
static void LapProgress_Update(uint32_t now);
static void LapProgress_ProcessTx(uint32_t now);
static void AimMode_UpdateOLED(uint32_t now);
static void AimSearch_Update(uint32_t now, uint8_t lost);
static uint16_t AimVision_CoastAxis(uint16_t lastTarget, uint16_t center,
                                    uint32_t lostAgeMs);
static void TraceKey_Process(uint32_t now);
static uint32_t StepperTimer_GetPrescaler(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define GIMBAL_SYSTEM_CORE_CLOCK_HZ 400000000UL
#define AIM_KEY_DEBOUNCE_MS 30u
#define TRACE_KEY_DEBOUNCE_MS 30u
#define AIM_MODE_CMD_PERIOD_MS 50u
#define AIM_MODE_CMD_REPEAT 3u
#define AIM_CIRCLE_DURATION_100MS 200u  // 20.0s 画完半径6cm圆
#define LAP_PROGRESS_TX_PERIOD_MS 50u
#define LAP_TURN_ENTER_DPS 18.0f
#define LAP_TURN_EXIT_DPS 8.0f
#define LAP_TURN_MIN_DEG 60.0f
#define LAP_TURN_MAX_DEG 150.0f
#define LAP_TURN_SETTLE_MS 120u
#define LAP_TURN_REARM_MS 300u
#define LAP_TURN_MIN_INTERVAL_MS 900u
#define AIM_VISION_TIMEOUT_MS 300u
#define AIM_VISION_COAST_HOLD_MS 450u
#define AIM_VISION_COAST_MAX_MS 1000u
#define AIM_VISION_CENTER_X 320u
#define AIM_VISION_CENTER_Y 240u
#define AIM_LOST_SEARCH_ENABLE 0u
#define AIM_SEARCH_HOLD_MS 100u
#define AIM_SEARCH_FIRST_LEG_MS 800u
#define AIM_SEARCH_FLIP_MS 1600u
#define AIM_SEARCH_MAX_MS 6000u
#define AIM_SEARCH_DELAY_US 6000u // 约167Hz/18.8deg/s，首段约15度，后续约±15度
#define OLED_UPDATE_PERIOD_MS 200u
#define OLED_KEEPALIVE_PERIOD_MS 2000u
#define OLED_LINE_COUNT 4u
#define OLED_LINE_CHARS 16u

static uint8_t s_KeyLastRaw = GPIO_PIN_SET;
static uint8_t s_KeyStable = GPIO_PIN_SET;
static uint32_t s_KeyLastChange = 0;

// Trace 录制按键 (PA1) 消抖状态, 与 AIM_KEY (PA0) 完全独立
static uint8_t s_TraceKeyLastRaw = GPIO_PIN_SET;
static uint8_t s_TraceKeyStable = GPIO_PIN_SET;
static uint32_t s_TraceKeyLastChange = 0;

static uint8_t s_ModeCmdSeq = 0;
static uint8_t s_ModeCmdRepeat = 0;
static uint32_t s_ModeCmdLastTx = 0;

typedef struct {
  uint8_t active;
  uint8_t yawValid;
  uint8_t directionValid;
  uint8_t directionPositive;
  uint8_t turnArmed;
  uint8_t turning;
  uint8_t turnCount;
  uint8_t txSeq;
  float lastYaw;
  float unwrappedYaw;
  float maxProgressDeg;
  float turnStartProgressDeg;
  float turnPeakDeg;
  uint32_t lastImuTick;
  uint32_t settleSince;
  uint32_t straightSince;
  uint32_t lastTurnTick;
  uint32_t lastTxTick;
  uint32_t armCircleFrameCount;
} LapProgressState_t;

static LapProgressState_t s_LapProgress;
static uint8_t s_LapProgressFrame[8];
static uint16_t s_LastValidVisionX = AIM_VISION_CENTER_X;
static uint16_t s_LastValidVisionY = AIM_VISION_CENTER_Y;
static uint32_t s_LastValidVisionTick = 0;

volatile uint8_t g_AimSearchActive = 0;
volatile uint8_t g_AimSearchDir = 1;
volatile uint16_t g_AimSearchDelayUs = 0;
static uint8_t s_SearchLostSeen = 0;
static uint8_t s_SearchFirstLeg = 1;
static uint32_t s_SearchLostSince = 0;
static uint32_t s_SearchLastFlip = 0;
static uint8_t s_OledPhase = 0;
static uint32_t s_OledLastKeepalive = 0;
static TraceStateName_t s_OledTraceState = TRACE_STATE_IDLE;
static uint8_t s_OledTraceStateValid = 0;
static char s_OledLineCache[OLED_LINE_COUNT][OLED_LINE_CHARS + 1u];
static uint8_t s_OledLineValidMask = 0;

static const char *AimMode_Name(AimMode_t mode) {
  switch (mode) {
  case AIM_MODE_SEARCH:
    return "SEARCH";
  case AIM_MODE_CENTER:
    return "CENTER";
  case AIM_MODE_CIRCLE6:
    return "CIRCLE6";
  default:
    return "UNKNOWN";
  }
}

static const char *TrackMode_Name(TrackMode_t mode) {
  switch (mode) {
  case TRACK_MODE_IDLE:
    return "IDLE";
  case TRACK_MODE_TARGET:
    return "TARGET";
  case TRACK_MODE_CIRCLE:
    return "CIRCLE";
  default:
    return "UNKNOWN";
  }
}

static uint16_t AimVision_CoastAxis(uint16_t lastTarget, uint16_t center,
                                    uint32_t lostAgeMs) {
  if (lostAgeMs <= AIM_VISION_COAST_HOLD_MS) {
    return lastTarget;
  }
  if (lostAgeMs >= AIM_VISION_COAST_MAX_MS) {
    return center;
  }

  int32_t error = (int32_t)lastTarget - (int32_t)center;
  uint32_t remain = AIM_VISION_COAST_MAX_MS - lostAgeMs;
  uint32_t decayMs = AIM_VISION_COAST_MAX_MS - AIM_VISION_COAST_HOLD_MS;
  int32_t scaledError =
      (int32_t)(((int64_t)error * (int64_t)remain) / (int64_t)decayMs);
  int32_t target = (int32_t)center + scaledError;
  if (target < 0) {
    target = 0;
  } else if (target > 65535) {
    target = 65535;
  }
  return (uint16_t)target;
}

static void AimMode_Next(void) {
  AimMode_t next;
  if (g_AimMode == AIM_MODE_SEARCH) {
    next = AIM_MODE_CENTER;
  } else if (g_AimMode == AIM_MODE_CENTER) {
    next = AIM_MODE_CIRCLE6;
  } else {
    next = AIM_MODE_SEARCH;
  }
  AimMode_Set(next);
}

uint8_t AimMode_Set(AimMode_t mode) {
  if (mode != AIM_MODE_SEARCH && mode != AIM_MODE_CENTER &&
      mode != AIM_MODE_CIRCLE6) {
    return 0;
  }

  g_AimMode = mode;
  VisualServo_Reset();
  LapProgress_Reset();
  AimMode_RequestTx();
  Shell_Printf("Aim mode: %s\r\n", AimMode_Name(g_AimMode));
  return 1;
}

static void AimMode_ProcessButton(uint32_t now) {
  uint8_t raw = HAL_GPIO_ReadPin(AIM_KEY_GPIO_Port, AIM_KEY_Pin);
  if (raw != s_KeyLastRaw) {
    s_KeyLastRaw = raw;
    s_KeyLastChange = now;
  }

  if ((now - s_KeyLastChange) >= AIM_KEY_DEBOUNCE_MS && raw != s_KeyStable) {
    s_KeyStable = raw;
    if (s_KeyStable == GPIO_PIN_RESET) {
      AimMode_Next();
    }
  }
}

/**
 * @brief  PA1 Trace 录制按键处理 (单击切换录制/停止)
 * @note   与 PA0 (AimMode) 完全独立. 状态机:
 *           IDLE/FULL + 单击 → Trace_StartAuto(100, 60s)   (擦除+录制期间云台自动停)
 *           RUNNING   + 单击 → Trace_Stop()                (立即停止并进入 WRITING)
 *           WRITING   + 单击 → 忽略 (刷盘中, 不应打断)
 */
static void TraceKey_Process(uint32_t now) {
  uint8_t raw = HAL_GPIO_ReadPin(TRACE_KEY_GPIO_Port, TRACE_KEY_Pin);
  if (raw != s_TraceKeyLastRaw) {
    s_TraceKeyLastRaw = raw;
    s_TraceKeyLastChange = now;
  }

  if ((now - s_TraceKeyLastChange) >= TRACE_KEY_DEBOUNCE_MS &&
      raw != s_TraceKeyStable) {
    s_TraceKeyStable = raw;
    if (s_TraceKeyStable == GPIO_PIN_RESET) { /* 下降沿 = 按下 */
      TraceStateName_t st = Trace_GetState();
      if (st == TRACE_STATE_RUNNING) {
        Trace_Stop();      /* 录制中 → 立即停止, 进入 WRITING */
      } else if (st == TRACE_STATE_IDLE || st == TRACE_STATE_FULL) {
        Trace_StartAuto(100, 60000UL);  /* 空闲 → 开始 60s 100Hz 自动录制 */
      }
      /* WRITING 期间按键忽略 */
    }
  }
}

static void AimMode_RequestTx(void) {
  s_ModeCmdRepeat = AIM_MODE_CMD_REPEAT;
  s_ModeCmdLastTx = 0;
}

// UART4反馈帧必须是 static 全局: DMA 异步发送, 函数返回后栈帧销毁,
// DMA 仍需读取 buffer, 不能用局部变量.
static uint8_t s_AimModeFrame[7];

static void AimMode_SendNow(void) {
  uint16_t param = (g_AimMode == AIM_MODE_CIRCLE6) ? AIM_CIRCLE_DURATION_100MS : 0;
  s_AimModeFrame[0] = 0xC0;
  s_AimModeFrame[1] = (uint8_t)g_AimMode;
  s_AimModeFrame[2] = s_ModeCmdSeq++;
  s_AimModeFrame[3] = (uint8_t)(param >> 8);
  s_AimModeFrame[4] = (uint8_t)(param & 0xFF);
  s_AimModeFrame[5] = s_AimModeFrame[1] ^ s_AimModeFrame[2] ^ s_AimModeFrame[3] ^ s_AimModeFrame[4];
  s_AimModeFrame[6] = 0x55;

  // DMA 异步发送. 若上一次 DMA 还没完成 (理论上 50ms 间隔 >> 0.15ms 发送时间,
  // 不应发生), 跳过本次而非阻塞等待.
  if (huart4.gState != HAL_UART_STATE_READY) {
    return;
  }
  HAL_UART_Transmit_DMA(&huart4, s_AimModeFrame, sizeof(s_AimModeFrame));
}

static void AimMode_ProcessTx(uint32_t now) {
  if (s_ModeCmdRepeat == 0)
    return;
  if (s_ModeCmdLastTx != 0 && (now - s_ModeCmdLastTx) < AIM_MODE_CMD_PERIOD_MS)
    return;

  AimMode_SendNow();
  s_ModeCmdLastTx = now;
  s_ModeCmdRepeat--;
}

static float LapProgress_WrapDelta(float delta) {
  while (delta > 180.0f)
    delta -= 360.0f;
  while (delta < -180.0f)
    delta += 360.0f;
  return delta;
}

static uint32_t LapProgress_GetImuTick(void) {
  if (g_ImuConfig.jy901s_available)
    return JY901S_GetLastUpdateMs();
  return g_ImuConfig.last_update_ms;
}

static void LapProgress_Reset(void) {
  memset(&s_LapProgress, 0, sizeof(s_LapProgress));
  s_LapProgress.turnArmed = 1u;
  s_LapProgress.armCircleFrameCount = g_CircleFrameCounter;
}

static void LapProgress_Start(uint32_t now) {
  LapProgress_Reset();
  s_LapProgress.active = 1u;
  s_LapProgress.lastTxTick = now - LAP_PROGRESS_TX_PERIOD_MS;
  if (g_ImuData.DataValid) {
    s_LapProgress.yawValid = 1u;
    s_LapProgress.lastYaw = g_ImuData.Yaw;
    s_LapProgress.lastImuTick = LapProgress_GetImuTick();
  }
}

static void LapProgress_FinishTurn(uint32_t now) {
  float turnDeg = s_LapProgress.turnPeakDeg;
  uint8_t validTurn =
      (turnDeg >= LAP_TURN_MIN_DEG && turnDeg <= LAP_TURN_MAX_DEG &&
       (s_LapProgress.turnCount == 0u ||
        (now - s_LapProgress.lastTurnTick) >= LAP_TURN_MIN_INTERVAL_MS));
  if (validTurn) {
    if (s_LapProgress.turnCount < 4u)
      s_LapProgress.turnCount++;
    s_LapProgress.lastTurnTick = now;
    float anchorDeg = (float)s_LapProgress.turnCount * 90.0f;
    if (s_LapProgress.maxProgressDeg < anchorDeg)
      s_LapProgress.maxProgressDeg = anchorDeg;
  } else if (s_LapProgress.turnCount == 0u) {
    s_LapProgress.directionValid = 0u;
    s_LapProgress.directionPositive = 0u;
    s_LapProgress.unwrappedYaw = 0.0f;
    s_LapProgress.maxProgressDeg = 0.0f;
  }
  s_LapProgress.turning = 0u;
  s_LapProgress.turnArmed = 0u;
  s_LapProgress.settleSince = 0u;
  s_LapProgress.straightSince = now;
}

static void LapProgress_Update(uint32_t now) {
  if (g_AimMode != AIM_MODE_CIRCLE6) {
    if (s_LapProgress.active)
      LapProgress_Reset();
    return;
  }

  if (!s_LapProgress.active) {
    if (g_CircleFrameCounter != s_LapProgress.armCircleFrameCount)
      LapProgress_Start(now);
    return;
  }

  uint32_t imuTick = LapProgress_GetImuTick();
  if (!g_ImuData.DataValid || imuTick == s_LapProgress.lastImuTick) {
    return;
  }
  s_LapProgress.lastImuTick = imuTick;

  float yaw = g_ImuData.Yaw;
  if (!s_LapProgress.yawValid) {
    s_LapProgress.yawValid = 1u;
    s_LapProgress.lastYaw = yaw;
    return;
  }

  float delta = LapProgress_WrapDelta(yaw - s_LapProgress.lastYaw);
  s_LapProgress.lastYaw = yaw;
  if (delta > 20.0f || delta < -20.0f)
    return;
  s_LapProgress.unwrappedYaw += delta;

  float gyro = g_ImuData.GyroZ;
  float absGyro = fabsf(gyro);
  if (!s_LapProgress.directionValid && absGyro >= LAP_TURN_ENTER_DPS) {
    s_LapProgress.directionValid = 1u;
    s_LapProgress.directionPositive = (gyro >= 0.0f) ? 1u : 0u;
  }

  if (!s_LapProgress.directionValid)
    return;

  float direction = s_LapProgress.directionPositive ? 1.0f : -1.0f;
  float progressDeg = direction * s_LapProgress.unwrappedYaw;
  if (progressDeg > s_LapProgress.maxProgressDeg)
    s_LapProgress.maxProgressDeg = progressDeg;

  float directionalGyro = direction * gyro;
  if (!s_LapProgress.turnArmed) {
    if (absGyro <= LAP_TURN_EXIT_DPS) {
      if (s_LapProgress.straightSince == 0u)
        s_LapProgress.straightSince = now;
      if ((now - s_LapProgress.straightSince) >= LAP_TURN_REARM_MS)
        s_LapProgress.turnArmed = 1u;
    } else {
      s_LapProgress.straightSince = 0u;
    }
    return;
  }

  if (!s_LapProgress.turning) {
    if (directionalGyro >= LAP_TURN_ENTER_DPS) {
      s_LapProgress.turning = 1u;
      s_LapProgress.turnStartProgressDeg = progressDeg;
      s_LapProgress.turnPeakDeg = 0.0f;
      s_LapProgress.settleSince = 0u;
    }
    return;
  }

  float turnDeg = progressDeg - s_LapProgress.turnStartProgressDeg;
  if (turnDeg > s_LapProgress.turnPeakDeg)
    s_LapProgress.turnPeakDeg = turnDeg;

  if (absGyro <= LAP_TURN_EXIT_DPS) {
    if (s_LapProgress.settleSince == 0u)
      s_LapProgress.settleSince = now;
    if ((now - s_LapProgress.settleSince) >= LAP_TURN_SETTLE_MS)
      LapProgress_FinishTurn(now);
  } else {
    s_LapProgress.settleSince = 0u;
  }
}

static void LapProgress_ProcessTx(uint32_t now) {
  if (!s_LapProgress.active ||
      (now - s_LapProgress.lastTxTick) < LAP_PROGRESS_TX_PERIOD_MS ||
      huart4.gState != HAL_UART_STATE_READY) {
    return;
  }

  float progressDeg = s_LapProgress.maxProgressDeg;
  if (progressDeg < 0.0f)
    progressDeg = 0.0f;
  if (progressDeg > 360.0f)
    progressDeg = 360.0f;
  uint16_t progressDeciDeg = (uint16_t)(progressDeg * 10.0f + 0.5f);
  uint8_t flags = 0x01u;
  if (s_LapProgress.directionValid) {
    flags |= 0x02u;
    if (s_LapProgress.directionPositive)
      flags |= 0x04u;
  }
  if (s_LapProgress.turning)
    flags |= 0x08u;
  if (s_LapProgress.turnCount >= 4u)
    flags |= 0x10u;
  if (g_ImuData.DataValid &&
      (now - LapProgress_GetImuTick()) <= 30u)
    flags |= 0x20u;

  s_LapProgressFrame[0] = 0xC1;
  s_LapProgressFrame[1] = s_LapProgress.txSeq++;
  s_LapProgressFrame[2] = s_LapProgress.turnCount;
  s_LapProgressFrame[3] = flags;
  s_LapProgressFrame[4] = (uint8_t)(progressDeciDeg >> 8);
  s_LapProgressFrame[5] = (uint8_t)(progressDeciDeg & 0xFFu);
  s_LapProgressFrame[6] = s_LapProgressFrame[1] ^ s_LapProgressFrame[2] ^
                          s_LapProgressFrame[3] ^ s_LapProgressFrame[4] ^
                          s_LapProgressFrame[5];
  s_LapProgressFrame[7] = 0x55;

  if (HAL_UART_Transmit_DMA(&huart4, s_LapProgressFrame,
                            sizeof(s_LapProgressFrame)) == HAL_OK) {
    s_LapProgress.lastTxTick = now;
  }
}

static void AimSearch_Update(uint32_t now, uint8_t lost) {
  if (lost && !AIM_LOST_SEARCH_ENABLE) {
    Stepper_StopVelocity(&myGimbal.AxisTilt);
    g_AimSearchActive = 0;
    g_AimSearchDelayUs = 0;
    s_SearchLostSeen = 0;
    return;
  }

  if (!lost) {
    if (g_AimSearchActive) {
      Stepper_StopVelocity(&myGimbal.AxisPan);
    }
    g_AimSearchActive = 0;
    g_AimSearchDelayUs = 0;
    s_SearchLostSeen = 0;
    return;
  }

  if (!s_SearchLostSeen) {
    s_SearchLostSeen = 1;
    s_SearchLostSince = now;
    g_AimSearchDir = (g_VisionX >= (uint16_t)VS_CENTER_X) ? 1u : 0u;
    s_SearchFirstLeg = 1;
    g_AimSearchActive = 0;
    g_AimSearchDelayUs = 0;
    Stepper_StopVelocity(&myGimbal.AxisTilt);
    return;
  }

  uint32_t lostElapsed = now - s_SearchLostSince;
  if (lostElapsed < AIM_SEARCH_HOLD_MS) {
    Stepper_StopVelocity(&myGimbal.AxisTilt);
    return;
  }
  if (lostElapsed >= AIM_SEARCH_MAX_MS) {
    Stepper_StopVelocity(&myGimbal.AxisTilt);
    g_AimSearchActive = 0;
    g_AimSearchDelayUs = 0;
    return;
  }

  if (!g_AimSearchActive) {
    g_AimSearchActive = 1;
    g_AimSearchDelayUs = AIM_SEARCH_DELAY_US;
    s_SearchLastFlip = now;
  } else {
    uint32_t legMs =
        s_SearchFirstLeg ? AIM_SEARCH_FIRST_LEG_MS : AIM_SEARCH_FLIP_MS;
    if ((now - s_SearchLastFlip) >= legMs) {
      g_AimSearchDir ^= 1u;
      s_SearchFirstLeg = 0;
      s_SearchLastFlip = now;
    }
  }

  Stepper_StopVelocity(&myGimbal.AxisTilt);
  VisualServo_ApplyPanDelay(g_AimSearchDir, g_AimSearchDelayUs);
}

static void AimMode_WriteOLEDLine(uint8_t line_index, const char *text) {
  if (line_index >= OLED_LINE_COUNT || text == NULL || !OLED_IsOnline())
    return;

  char padded[OLED_LINE_CHARS + 1u];
  memset(padded, ' ', OLED_LINE_CHARS);
  padded[OLED_LINE_CHARS] = '\0';

  size_t len = 0;
  while (len < OLED_LINE_CHARS && text[len] != '\0')
    len++;
  memcpy(padded, text, len);

  uint8_t mask = (uint8_t)(1u << line_index);
  if ((s_OledLineValidMask & mask) != 0u &&
      memcmp(s_OledLineCache[line_index], padded, sizeof(padded)) == 0) {
    return;
  }

  OLED_ShowString(0, (uint8_t)(line_index * 2u), padded, 16);
  if (OLED_IsOnline()) {
    memcpy(s_OledLineCache[line_index], padded, sizeof(padded));
    s_OledLineValidMask |= mask;
  }
}

static void AimMode_UpdateOLED(uint32_t now) {
  if (!OLED_IsOnline()) {
    if ((now - s_OledLastKeepalive) < OLED_KEEPALIVE_PERIOD_MS)
      return;
    s_OledLastKeepalive = now;
    if (!OLED_TryRecover())
      return;
    s_OledLineValidMask = 0;
    s_OledTraceStateValid = 0;
  } else if ((now - s_OledLastKeepalive) >= OLED_KEEPALIVE_PERIOD_MS) {
    s_OledLastKeepalive = now;
    OLED_Display_On();
    if (!OLED_IsOnline())
      return;
    s_OledLineValidMask = 0;
    s_OledTraceStateValid = 0;
  }

  TraceStateName_t st = Trace_GetState();
  uint8_t stateChanged =
      (!s_OledTraceStateValid || st != s_OledTraceState) ? 1u : 0u;
  if (stateChanged) {
    s_OledTraceState = st;
    s_OledTraceStateValid = 1u;
    s_OledPhase = 0;
  }

  if (!stateChanged &&
      (now - last_oled_time) < OLED_UPDATE_PERIOD_MS) {
    return;
  }
  last_oled_time = now;

  char line[22];

  /* ---- Trace RUNNING: 每次最多刷新一行，避免阻塞100Hz控制环 ---- */
  if (st == TRACE_STATE_RUNNING) {
    switch (s_OledPhase) {
    case 0:
      AimMode_WriteOLEDLine(0, "TRACE RUN");
      break;
    case 1: {
      uint32_t remain = Trace_GetRemainMs();
      uint32_t remain_s = (remain + 999UL) / 1000UL;
      snprintf(line, sizeof(line), "Remain:%2lu s", remain_s);
      AimMode_WriteOLEDLine(1, line);
      break;
    }
    case 2:
      snprintf(line, sizeof(line), "Rec %-4lu/%-4lu", Trace_GetRecordCount(),
               (unsigned long)TRACE_RAM_RECORD_MAX);
      AimMode_WriteOLEDLine(2, line);
      break;
    default:
      snprintf(line, sizeof(line), "MODE:%-10s", AimMode_Name(g_AimMode));
      AimMode_WriteOLEDLine(3, line);
      break;
    }
    s_OledPhase = (s_OledPhase + 1u) & 0x03u;
    return;
  }

  /* ---- Trace WRITING: 同样分四相刷新 ---- */
  if (st == TRACE_STATE_WRITING) {
    switch (s_OledPhase) {
    case 0:
      AimMode_WriteOLEDLine(0, "TRACE SAVE");
      break;
    case 1:
      snprintf(line, sizeof(line), "%-4lu/%-4lu", Trace_GetSaveProgress(),
               Trace_GetRecordCount());
      AimMode_WriteOLEDLine(1, line);
      break;
    case 2:
      AimMode_WriteOLEDLine(2, "SAVING TO FLASH");
      break;
    default:
      snprintf(line, sizeof(line), "MODE:%-10s", AimMode_Name(g_AimMode));
      AimMode_WriteOLEDLine(3, line);
      break;
    }
    s_OledPhase = (s_OledPhase + 1u) & 0x03u;
    return;
  }

  /* ---- IDLE/FULL: 保留原有 4 行分时轮询 (MODE/LOCK+RX/ERR/搜索状态) ---- */
  uint32_t rxAge = (g_LastFrameTick == 0) ? 9999u : (now - g_LastFrameTick);
  if (rxAge > 9999u)
    rxAge = 9999u;

  switch (s_OledPhase) {
  case 0:
    snprintf(line, sizeof(line), "MODE:%-10s", AimMode_Name(g_AimMode));
    AimMode_WriteOLEDLine(0, line);
    break;
  case 1:
    snprintf(line, sizeof(line), "LOCK:%-3s RX:%4lu",
             g_VisionLost ? "NO" : "OK", rxAge);
    AimMode_WriteOLEDLine(1, line);
    break;
  case 2:
    snprintf(line, sizeof(line), "ERR:%4d,%4d",
             (int)g_VisualServo.ErrPixelX, (int)g_VisualServo.ErrPixelY);
    AimMode_WriteOLEDLine(2, line);
    break;
  default:
    if (g_VisionLost) {
      if (g_AimSearchActive) {
        snprintf(line, sizeof(line), "SEA:PAN %-5s",
                 g_AimSearchDir ? "RIGHT" : "LEFT");
      } else if (s_SearchLostSeen &&
                 (now - s_SearchLostSince) < AIM_SEARCH_HOLD_MS) {
        snprintf(line, sizeof(line), "SEA:HOLD      ");
      } else {
        snprintf(line, sizeof(line), "SEA:STOP      ");
      }
    } else if (g_AimMode == AIM_MODE_CIRCLE6) {
      snprintf(line, sizeof(line), "CIR:%u WP:%03u", g_CircleId,
               g_WaypointIdx);
    } else {
      snprintf(line, sizeof(line), "TRK:%-10s", TrackMode_Name(g_TrackMode));
    }
    AimMode_WriteOLEDLine(3, line);
    break;
  }
  s_OledPhase = (s_OledPhase + 1u) & 0x03u;
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
  if (SystemCoreClock != GIMBAL_SYSTEM_CORE_CLOCK_HZ) {
    Error_Handler();
  }

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();  // Pan Step PWM
  MX_TIM4_Init();  // Tilt Step PWM
  MX_I2C2_Init();  // JY901S IMU
  MX_I2C4_Init();  // OLED 显示屏
  MX_UART4_Init(); // Vision UART4
  MX_IWDG_Init(); // 独立看门狗（先启动，后续 IMU 校准会阻塞 ~1 秒）
/* USER CODE BEGIN 2 */
  // 初始化DWT计数器（仅用于精确延时和诊断时间戳）
  DWT_Init();

  // 立即喂狗一次（吸收 HAL_Init + 外设初始化的耗时）
  HAL_IWDG_Refresh(&hiwdg);

  // ========== 配置水平轴（Pan） ==========
  // Step信号: PC6 (TIM3_CH1 PWM), Dir: PD1, Enable: PD4
  // MS1: PD5, MS2: PD6 (16 细分), CLK: GND
  myGimbal.AxisPan.StepPort = GPIOC;     // 已废弃，改用PWM
  myGimbal.AxisPan.StepPin = GPIO_PIN_6; // 已废弃，改用PWM
  myGimbal.AxisPan.DirPort = GPIOD;
  myGimbal.AxisPan.DirPin = GPIO_PIN_1;
  myGimbal.AxisPan.EnPort = GPIOD;
  myGimbal.AxisPan.EnPin = GPIO_PIN_4;         // 独立使能引脚
  myGimbal.AxisPan.Ms1Port = GPIOD;
  myGimbal.AxisPan.Ms1Pin = GPIO_PIN_5;        // 细分 MS1
  myGimbal.AxisPan.Ms2Port = GPIOD;
  myGimbal.AxisPan.Ms2Pin = GPIO_PIN_6;        // 细分 MS2
  myGimbal.AxisPan.htim = &htim3;              // PWM定时器
  myGimbal.AxisPan.TimChannel = TIM_CHANNEL_1; // TIM3_CH1
  myGimbal.AxisPan.StepsPerRev = 3200;         // 1.8°电机 × 16细分
  myGimbal.AxisPan.GearRatio = 1.0f;
  myGimbal.AxisPan.ReverseDir = 0; // dir=1(代码正向=右旋) → DIR=HIGH → 物理右转 (GOTO 30 0 实测验证)
  // S曲线参数 - 视觉追踪优化
  // 速度范围: 1kHz ~ 2.5kHz
  // 优化: 峰值2.5kHz使44步(5°)运动耗时~25ms > 帧间隔16ms，电机跨帧连续转动
  //       消除高频启停(原10kHz下8.8ms转完+停7ms的60Hz启停冲击/咔咔声)
  //       加速度大幅降低，带载不失步
  myGimbal.AxisPan.MinSpeedDelay = 400;  // 最高速度：400μs延时 = 2.5kHz
  myGimbal.AxisPan.MaxSpeedDelay = 1000; // 起止速度：1000μs延时 = 1kHz
  myGimbal.AxisPan.AccelSteps = 400;     // 加速步数
  // 注意：如需在线调整，可用Shell命令 "SPEED <min_us> <max_us>"

  // ========== 配置俯仰轴（Tilt） ==========
  // Step信号: PD14 (TIM4_CH3 PWM), Dir: PD3, Enable: PD7
  // MS1: PD8, MS2: PD9 (16 细分), CLK: GND
  // 注意：原 PD12 与 QSPI_BK1_IO1 冲突，改用 PD14；原 EN 共享 PD4 已拆为独立 PD7
  myGimbal.AxisTilt.StepPort = GPIOD;      // 已废弃，改用PWM
  myGimbal.AxisTilt.StepPin = GPIO_PIN_14; // 已废弃，改用PWM
  myGimbal.AxisTilt.DirPort = GPIOD;
  myGimbal.AxisTilt.DirPin = GPIO_PIN_3;
  myGimbal.AxisTilt.EnPort = GPIOD;
  myGimbal.AxisTilt.EnPin = GPIO_PIN_7;         // 独立使能引脚（原共享 PD4 已拆分）
  myGimbal.AxisTilt.Ms1Port = GPIOD;
  myGimbal.AxisTilt.Ms1Pin = GPIO_PIN_8;        // 细分 MS1
  myGimbal.AxisTilt.Ms2Port = GPIOD;
  myGimbal.AxisTilt.Ms2Pin = GPIO_PIN_9;        // 细分 MS2
  myGimbal.AxisTilt.htim = &htim4;              // 独立 PWM定时器
  myGimbal.AxisTilt.TimChannel = TIM_CHANNEL_3; // TIM4_CH3
  myGimbal.AxisTilt.StepsPerRev = 3200;
  myGimbal.AxisTilt.GearRatio = 1.0f;
  myGimbal.AxisTilt.ReverseDir = 0;
  // S曲线参数 - 视觉追踪优化 (与Pan一致, 详见Pan轴注释)
  myGimbal.AxisTilt.MinSpeedDelay = 400;  // 最高速度：400μs = 2.5kHz
  myGimbal.AxisTilt.MaxSpeedDelay = 1000;
  myGimbal.AxisTilt.AccelSteps = 400;

  // 初始化云台和串口Shell
  Gimbal_Init(&myGimbal);
  VisualServo_Init(); // 初始化视觉伺服 PID 控制器
  Shell_Init();
  VisionUart_Init(); // 初始化视觉串口
  Logger_Init();
  Trace_Init();   // 初始化 trace 记录模块 (读 Flash 头恢复状态)
  AimMode_RequestTx(); // 上电后同步默认模式给 MaixCAM2

  // 初始化OLED显示屏
  OLED_Init();
  OLED_Clear();
  OLED_ShowString(0, 0, "STM32H750 Gimbal", 16);
  OLED_ShowString(0, 2, "Initializing...", 16);

  // 初始化IMU传感器
  IMU_Init();
  // 喂狗（IMU 陀螺校准阻塞约 1 秒）
  HAL_IWDG_Refresh(&hiwdg);
  OLED_ShowString(0, 2, "IMU Ready      ", 16);
  if (g_ImuData.InitSuccess) {
    OLED_ShowString(0, 4, "Sensor OK      ", 16);
  } else {
    OLED_ShowString(0, 4, "Sensor Failed  ", 16);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    // 喂狗（主循环每轮刷新，超时约 32 秒，足以容忍偶发的阻塞操作）
    HAL_IWDG_Refresh(&hiwdg);

    // 处理串口命令
    Shell_Loop();

    // 处理视觉数据
    VisionUart_Loop();

    // IMU数据更新（200Hz）
    uint32_t now = HAL_GetTick();
    AimMode_ProcessButton(now);
    AimMode_ProcessTx(now);
    TraceKey_Process(now);

    if (now - last_imu_time >= 5) {
      float dt = (now - last_imu_time) / 1000.0f;
      last_imu_time = now;
      IMU_Update(dt);
    }
    LapProgress_Update(now);
    LapProgress_ProcessTx(now);

    // 视觉伺服控制环（100Hz, 数据流与控制环解耦）
    // 使用 g_VisionX/Y/Lost 缓存(由 VisionUart_Loop 更新), 而非事件驱动调用
    // 作用: 丢帧时缓存坐标保持, 控制环继续运行, 电机持续运动不断流
    if (now - last_vs_time >= 10) {
      last_vs_time = now;
      uint8_t visionLost =
          g_VisionLost || (g_LastFrameTick == 0) ||
          ((now - g_LastFrameTick) > AIM_VISION_TIMEOUT_MS);
      if (!visionLost) {
        s_LastValidVisionX = g_VisionX;
        s_LastValidVisionY = g_VisionY;
        s_LastValidVisionTick = g_LastFrameTick;
      }
      if (visionLost) {
        g_VisionLost = 1;
        g_TrackMode = TRACK_MODE_IDLE;
        uint32_t lostAge = (s_LastValidVisionTick == 0)
                               ? AIM_VISION_COAST_MAX_MS + 1u
                               : (now - s_LastValidVisionTick);
        if (lostAge <= AIM_VISION_COAST_MAX_MS) {
          uint16_t coastX = AimVision_CoastAxis(
              s_LastValidVisionX, AIM_VISION_CENTER_X, lostAge);
          uint16_t coastY = AimVision_CoastAxis(
              s_LastValidVisionY, AIM_VISION_CENTER_Y, lostAge);
          AimSearch_Update(now, 0);
          VisualServo_Update(coastX, coastY, 0);
        } else {
          VisualServo_Update(g_VisionX, g_VisionY, 1);
          AimSearch_Update(now, 1);
        }
      } else if (g_VisionControlMode == VISION_CTRL_HOLD) {
        // HOLD 是真正的停止保持，不再继续追上一帧的大误差。
        AimSearch_Update(now, 0);
        VisualServo_Update(g_VisionX, g_VisionY, 1);
      } else {
        AimSearch_Update(now, 0);
        VisualServo_Update(g_VisionX, g_VisionY, 0);
      }
      // trace 采集 (100Hz, 零阻塞, 只写 RAM). 采样率分频在内部处理
      Trace_Sample(1);
    }
    // trace 刷写检查 (页满时写一页 Flash, 在控制环 tick 判定之外)
    Trace_Flush();
    Trace_Service();
    AimMode_UpdateOLED(now);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
   */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
   */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
  }

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 32;
  RCC_OscInitStruct.PLL.PLLN = 200;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                                RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void) {

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) !=
      HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) !=
      HAL_OK) {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
}

static uint32_t StepperTimer_GetPrescaler(void) {
  RCC_ClkInitTypeDef clockConfig = {0};
  uint32_t flashLatency = 0;
  uint32_t timerClockHz = HAL_RCC_GetPCLK1Freq();

  HAL_RCC_GetClockConfig(&clockConfig, &flashLatency);
  if (clockConfig.APB1CLKDivider != RCC_APB1_DIV1) {
    timerClockHz *= 2U;
  }
  if (timerClockHz == 0U ||
      (timerClockHz % STEPPER_TIMER_COUNTER_HZ) != 0U) {
    Error_Handler();
  }
  return (timerClockHz / STEPPER_TIMER_COUNTER_HZ) - 1U;
}

/**
 * @brief TIM3 Initialization Function (PWM One-Pulse Mode for Pan Stepper)
 * @note  PC6 = TIM3_CH1 (Pan Step)
 * @note  每次启用计数器后生成一个 2μs 脉冲并自动停止
 */
static void MX_TIM3_Init(void) {
  TIM_OC_InitTypeDef sConfigOC = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // 使能 TIM3 和 GPIOC 时钟
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  // 配置 PC6 为 TIM3_CH1 复用功能 (AF2)
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // TIM3 基本配置: APB1 Timer 时钟自动换算到1MHz计数频率
  // PWM2模式: 周期末输出2μs高电平，OPM停止后保持LOW
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = StepperTimer_GetPrescaler();
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = STEPPER_MIN_PERIOD_US - 1U;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
    Error_Handler();
  }

  // 启用单脉冲模式 (One-Pulse Mode)
  // 计数器在更新事件后自动停止
  htim3.Instance->CR1 |= TIM_CR1_OPM;

  // CCR表示脉冲上升沿位置，运行时随ARR同步更新
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = STEPPER_MIN_PERIOD_US - STEPPER_PULSE_WIDTH_US;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  // 配置 CH1 (PC6 - Pan Step)
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
  __HAL_TIM_DISABLE_OCxPRELOAD(&htim3, TIM_CHANNEL_1);

  // 仅使能输出通道，不启动计数器，避免初始化阶段产生多余STEP脉冲
  TIM_CCxChannelCmd(htim3.Instance, TIM_CHANNEL_1, TIM_CCx_ENABLE);
  __HAL_TIM_DISABLE(&htim3);
  __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_UPDATE);
  __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_UPDATE);
  HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM3_IRQn);
}

/**
 * @brief TIM4 Initialization Function (PWM One-Pulse Mode for Tilt Stepper)
 * @note  PD14 = TIM4_CH3 (Tilt Step)
 */
static void MX_TIM4_Init(void) {
  TIM_OC_InitTypeDef sConfigOC = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // 使能 TIM4 和 GPIOD 时钟
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  // 配置 PD14 为 TIM4_CH3 复用功能 (AF2)
  GPIO_InitStruct.Pin = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  // TIM4 配置: APB1 Timer 时钟自动换算到1MHz计数频率
  // PWM2模式: 周期末输出2μs高电平，OPM停止后保持LOW
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = StepperTimer_GetPrescaler();
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = STEPPER_MIN_PERIOD_US - 1U;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) {
    Error_Handler();
  }

  // 启用单脉冲模式
  htim4.Instance->CR1 |= TIM_CR1_OPM;

  // CCR表示脉冲上升沿位置，运行时随ARR同步更新
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = STEPPER_MIN_PERIOD_US - STEPPER_PULSE_WIDTH_US;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  // 配置 CH3 (PD14 - Tilt Step)
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
    Error_Handler();
  }
  __HAL_TIM_DISABLE_OCxPRELOAD(&htim4, TIM_CHANNEL_3);

  // 仅使能输出通道，不启动计数器，避免初始化阶段产生多余STEP脉冲
  TIM_CCxChannelCmd(htim4.Instance, TIM_CHANNEL_3, TIM_CCx_ENABLE);
  __HAL_TIM_DISABLE(&htim4);
  __HAL_TIM_DISABLE_IT(&htim4, TIM_IT_UPDATE);
  __HAL_TIM_CLEAR_IT(&htim4, TIM_IT_UPDATE);
  HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

/**
 * @brief I2C2 Initialization Function (JY901S IMU)
 * @note  PB10 = I2C2_SCL, PB11 = I2C2_SDA (AF4)
 * @note  400kHz Fast Mode, with DMA RX support
 */
static void MX_I2C2_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // 使能时钟
  __HAL_RCC_I2C2_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  // 配置 PB10/PB11 为 I2C2 复用功能 (AF4)
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // I2C2 配置: 400kHz Fast Mode
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x00B03FDB; // 400kHz @ 200MHz (PCLK1=100MHz)
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) {
    Error_Handler();
  }

  // DMA RX 配置 (DMA1 Stream2)
  hdma_i2c2_rx.Instance = DMA1_Stream2;
  hdma_i2c2_rx.Init.Request = DMA_REQUEST_I2C2_RX;
  hdma_i2c2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_i2c2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_i2c2_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_i2c2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_i2c2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_i2c2_rx.Init.Mode = DMA_NORMAL;
  hdma_i2c2_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_i2c2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_i2c2_rx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&hi2c2, hdmarx, hdma_i2c2_rx);

  // DMA 中断
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);

  // I2C2 事件中断
  HAL_NVIC_SetPriority(I2C2_EV_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);

  // I2C2 错误中断：确保DMA失败后驱动可以释放忙状态并重试
  HAL_NVIC_SetPriority(I2C2_ER_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
}

/**
 * @brief I2C4 Initialization Function (OLED Display)
 * @note  PB8 = I2C4_SCL, PB9 = I2C4_SDA (AF6)
 * @note  400kHz Fast Mode, blocking mode
 */
static void MX_I2C4_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // 使能时钟
  __HAL_RCC_I2C4_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  // 配置 PB8/PB9 为 I2C4 复用功能 (AF6)
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF6_I2C4;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  // I2C4 配置: 400kHz Fast Mode
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x00B03FDB; // 400kHz
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief UART4 Initialization Function (Vision Data)
 * @note  PC10 = UART4_TX, PC11 = UART4_RX (AF8)
 * @note  Wi-Fi mode: PC10 -> ESP32-S3 RX, PC11 <- ESP32-S3 TX, common GND
 * @note  460800 baud, DMA RX Circular Mode
 */
static void MX_UART4_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  // 配置 UART4 时钟源
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_UART4;
  PeriphClkInitStruct.Usart234578ClockSelection =
      RCC_USART234578CLKSOURCE_D2PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) {
    Error_Handler();
  }

  // 使能时钟
  __HAL_RCC_UART4_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  // 配置 PC10 (TX), PC11 (RX) 为 UART4 复用功能 (AF8)
  // 可直连 MaixCAM2, 也可连接 ESP32-S3 UDP-UART 网关
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // UART4 配置: 460800 baud
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 460800;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK) {
    Error_Handler();
  }

  // DMA RX 配置 (DMA1_Stream3, Circular Mode)
  hdma_uart4_rx.Instance = DMA1_Stream3;
  hdma_uart4_rx.Init.Request = DMA_REQUEST_UART4_RX;
  hdma_uart4_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_uart4_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart4_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart4_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart4_rx.Init.Mode = DMA_CIRCULAR;
  hdma_uart4_rx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart4_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart4_rx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart4, hdmarx, hdma_uart4_rx);

  // DMA TX 配置 (DMA1_Stream4, Normal Mode) — 0xC0 模式命令异步发送
  hdma_uart4_tx.Instance = DMA1_Stream4;
  hdma_uart4_tx.Init.Request = DMA_REQUEST_UART4_TX;
  hdma_uart4_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_uart4_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_uart4_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_uart4_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_uart4_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_uart4_tx.Init.Mode = DMA_NORMAL;
  hdma_uart4_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_uart4_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_uart4_tx) != HAL_OK) {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart4, hdmatx, hdma_uart4_tx);

  // UART4 中断配置 (优先级降为 1,不可抢占步进 ISR)
  HAL_NVIC_SetPriority(UART4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(UART4_IRQn);

  // DMA1_Stream4 中断 (TX 完成后释放 huart4.gState, 与 USART1 TX 同风格)
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
}

/**
 * @brief IWDG Initialization Function (Independent Watchdog)
 * @note  LSI ≈ 32kHz, Prescaler=256, Reload=4095
 *        超时 = 32000 / 256 * (4095+1) ≈ 32.7 秒
 *        给系统充足时间完成启动（含 Logger Flash 扫描、IMU 校准）
 *        主循环每轮调用 HAL_IWDG_Refresh 喂狗
 *        HardFault/Error_Handler 不喂狗，~33 秒后自动复位
 */
static void MX_IWDG_Init(void) {
  hiwdg.Instance = IWDG1;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
  hiwdg.Init.Reload = 4095U;
  hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief  UART Error Callback Dispatcher
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    Shell_ErrorCallback(huart);
  } else if (huart->Instance == UART4) {
    VisionUart_ErrorCallback(huart);
  }
}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void) {

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  // 所有 DMA 优先级为1,不可抢占步进 TIM3/TIM4 ISR (优先级0)
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration (UART4 Vision RX) */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE(); // PC6/PC7 用于 TIM3 PWM

  /*Configure GPIO pin : PA0 Aim Mode Key (active-low, internal pull-up) */
  GPIO_InitStruct.Pin = AIM_KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(AIM_KEY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA1 Trace Record Key (active-low, internal pull-up)
   * PCB 重绘后接入; 当前未接按键时上拉默认高 = 未按下, 不会误触发录制 */
  GPIO_InitStruct.Pin = TRACE_KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(TRACE_KEY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin Output Level
   * PD1 (Pan Dir)  = 0 (复位方向)
   * PD3 (Tilt Dir) = 0 (复位方向)
   * PD4 (Pan EN)   = 1 (先禁用，等待 Gimbal_Init 使能；TMC2209 EN 低有效)
   * PD5 (Pan MS1)  = 1 (16 细分)
   * PD6 (Pan MS2)  = 1 (16 细分)
   * PD7 (Tilt EN)  = 1 (先禁用)
   * PD8 (Tilt MS1) = 1 (16 细分)
   * PD9 (Tilt MS2) = 1 (16 细分)
   */
  HAL_GPIO_WritePin(GPIOD,
                    GPIO_PIN_1 | GPIO_PIN_3,                          // DIR=0
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD,
                    GPIO_PIN_4 | GPIO_PIN_7,                          // EN=1(禁用)
                    GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOD,
                    GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_8 | GPIO_PIN_9, // MS=1(16细分)
                    GPIO_PIN_SET);

  /*Configure GPIO pins : Pan/Tilt 方向、使能、细分控制引脚 (PD1,3-9)
   * PD1  = Pan DIR,  PD3  = Tilt DIR
   * PD4  = Pan EN,   PD7  = Tilt EN
   * PD5  = Pan MS1,  PD6  = Pan MS2
   * PD8  = Tilt MS1, PD9  = Tilt MS2
   */
  GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
                        GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* MPU Configuration */

void MPU_Config(void) {
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
   */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

  uint32_t irqWasDisabled = __get_PRIMASK();
  uint32_t inException = __get_IPSR();

  // 先关闭两轴驱动，避免诊断输出期间继续按最后速度运动。
  Stepper_Enable(&myGimbal.AxisPan, 0);
  Stepper_Enable(&myGimbal.AxisTilt, 0);

  // 1. 初始化LED (PC13)
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // 2. 中断仍可用时，尽力通过 UART/OLED 输出；超时依赖 SysTick。
  const char *msg = "\r\n!!! SYSTEM HAL ERROR !!!\r\n";
  if (irqWasDisabled == 0u && inException == 0u &&
      huart1.Instance == USART1) {
    HAL_UART_Transmit(&huart1, (uint8_t *)msg, strlen(msg), 100);
  }

  // 注: 已移除故障态的 Logger_Init()/Logger_Print() 调用
  // 原因: Logger 依赖 QSPI,故障根因可能是 QSPI 本身;且关中断后做
  //       1MB 扇区扫描有阻塞风险。正常运行时日志已通过 Logger_Print 记录。

  // 3. OLED 仅在已初始化且 SysTick 可用时 best-effort 显示。
  //    不再调用含 HAL_Delay() 的 OLED_Init()，避免关中断后永久卡死。
  if (irqWasDisabled == 0u && inException == 0u && OLED_IsOnline()) {
    OLED_Clear();
    OLED_ShowString(0, 0, "SYSTEM ERROR", 16);
    OLED_ShowString(0, 2, "Please Reset", 16);
  }

  // 4. 输出完成后再关闭中断，进入稳定故障态。
  __disable_irq();

  // 5. 死循环 + LED闪烁
  while (1) {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    for (__IO uint32_t i = 0; i < 2000000; i++)
      ;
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
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */

  uint32_t irqWasDisabled = __get_PRIMASK();
  uint32_t inException = __get_IPSR();

  // 断言属于不可恢复故障，先禁用电机驱动。
  Stepper_Enable(&myGimbal.AxisPan, 0);
  Stepper_Enable(&myGimbal.AxisTilt, 0);

  // 1. 初始化LED (PC13)
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  // 2. 串口发送断言信息 (超时 100ms)
  char buffer[128];
  snprintf(buffer, sizeof(buffer), "\r\n[ASSERT] File: %s, Line: %lu\r\n", file,
           line);
  if (irqWasDisabled == 0u && inException == 0u &&
      huart1.Instance == USART1) {
    HAL_UART_Transmit(&huart1, (uint8_t *)buffer, strlen(buffer), 100);
  }

  // 注: 已移除故障态的 Logger_Init()/Logger_Print(),原因同 Error_Handler

  // 3. OLED 已在线时才显示，不在异常路径重新初始化。
  if (irqWasDisabled == 0u && inException == 0u && OLED_IsOnline()) {
    OLED_Clear();
    OLED_ShowString(0, 0, "ASSERT FAIL!", 16);
    OLED_ShowString(0, 2, "Line:", 16);
    OLED_ShowNum(40, 2, line, 5, 16);
  }

  // 4. 输出完成后关闭中断。
  __disable_irq();

  // 5. 快速闪烁 LED
  while (1) {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    for (__IO uint32_t i = 0; i < 500000; i++)
      ;
  }
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
