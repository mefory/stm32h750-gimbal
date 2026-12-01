/**
 * @file    visual_servo.c
 * @brief   视觉伺服 速度环控制模块实现
 * @details 纯速度环追踪：误差线性映射到目标转速 + 加速度限制(ramp)
 *          电机持续平滑变速转动，无脉冲启停、无命令丢失、无需PID调参
 *          适配: MaixCAM2 (OS04D10 @ 640x480) → STM32 UART4
 */

#include "visual_servo.h"
#include "gimbal.h"
#include "jy901s.h"
#include "shell.h"
#include <math.h>
#include <stdlib.h>

/* 外部变量 ------------------------------------------------------------*/
extern Gimbal_t myGimbal;

/* 全局变量 ------------------------------------------------------------*/
VisualServo_t g_VisualServo;
uint8_t g_VisualServoDebug = 0; ///< 视觉伺服实时诊断打印开关 (1=开)

/* 私有变量 (诊断用) ---------------------------------------------------*/
#define VSDBG_EVERY 20u                ///< 诊断打印限频 (每 N 帧打印一次)
static uint32_t vsDbgFrameCnt = 0; ///< 诊断帧计数器 (限频打印)

static uint8_t s_panFeedforwardEnabled = VS_PAN_FF_DEFAULT_ENABLE;
static float s_panFeedforwardGain = VS_PAN_FF_DEFAULT_GAIN;
static float s_panBaseGyroDps = 0.0f;
static float s_panFeedforwardDps = 0.0f;
static float s_panOutputDps = 0.0f;
static uint32_t s_panImuAgeMs = 0xFFFFFFFFu;
static uint32_t s_panGyroFilterTick = 0xFFFFFFFFu;

static uint8_t s_rangeAdaptEnabled = VS_ADAPT_DEFAULT_ENABLE;
static uint8_t s_rangeScaleCode = 0;
static float s_rangeRawScale = 0.0f;
static float s_rangeFilteredScale = 0.0f;
static float s_rangeReference = VS_ADAPT_DEFAULT_REFERENCE;
static float s_rangeGainFar = VS_ADAPT_DEFAULT_GAIN_FAR;
static float s_rangeGainNear = VS_ADAPT_DEFAULT_GAIN_NEAR;
static float s_rangeFilterAlpha = VS_ADAPT_DEFAULT_ALPHA;
static float s_rangeGain = 1.0f;
static uint32_t s_rangeLastFrameTick = 0xFFFFFFFFu;

/* 私有函数 ------------------------------------------------------------*/

/**
 * @brief  像素误差绝对值映射到目标延时(速度)
 * @param  absErrPx: 像素误差绝对值
 * @return 目标延时(us), 越小越快
 * @note   误差=0 → VS_VEL_SPEED_MIN(最慢)
 *         误差≥VS_VEL_ERR_FULL → VS_VEL_SPEED_MAX(最快)
 *         中间线性插值
 */
static uint32_t MapErrorToDelay(float absErrPx, uint32_t speedMin,
                                uint32_t speedMax, float errFull) {
  if (absErrPx >= errFull)
    return speedMax;
  // 线性映射: 误差比例 → 速度比例
  // ratio=0(误差小) → 用 SPEED_MIN(慢); ratio=1(误差大) → 用 SPEED_MAX(快)
  float ratio = absErrPx / errFull;
  // delay = MIN - ratio * (MIN - MAX)
  float delay = (float)speedMin - ratio * (float)(speedMin - speedMax);
  if (delay < (float)speedMax)
    delay = (float)speedMax;
  return (uint32_t)delay;
}

/**
 * @brief  加速度限制: 当前延时向目标延时平滑过渡
 * @param  curDelay: 当前延时
 * @param  tgtDelay: 目标延时
 * @return 限制变化量后的延时
 * @note   每周期延时变化不超过 VS_VEL_RAMP_STEP(us)
 *         防止阶跃变速导致失步
 */
static uint32_t RampDelay(uint32_t curDelay, uint32_t tgtDelay,
                          uint32_t rampStep, uint32_t startDelay) {
  if (curDelay == 0) {
    // 首次启动或刚停止: 从最慢(安全)速度开始
    return startDelay;
  }
  if (tgtDelay > curDelay) {
    // 减速: 延时增大
    uint32_t diff = tgtDelay - curDelay;
    if (diff > rampStep)
      diff = rampStep;
    return curDelay + diff;
  } else {
    // 加速: 延时减小
    uint32_t diff = curDelay - tgtDelay;
    if (diff > rampStep)
      diff = rampStep;
    return curDelay - diff;
  }
}

static float ClampFloat(float value, float minVal, float maxVal) {
  if (value < minVal)
    return minVal;
  if (value > maxVal)
    return maxVal;
  return value;
}

static float DecodeRangeScale(uint8_t code) {
  if (code == 0)
    return 0.0f;
  if (code > VS_ADAPT_SCALE_CODE_MAX)
    code = VS_ADAPT_SCALE_CODE_MAX;
  float ratio = (float)(code - 1u) / (float)(VS_ADAPT_SCALE_CODE_MAX - 1u);
  return VS_ADAPT_SCALE_MIN +
         ratio * (VS_ADAPT_SCALE_MAX - VS_ADAPT_SCALE_MIN);
}

static void RecalculateRangeGain(void) {
  if (!s_rangeAdaptEnabled || s_rangeFilteredScale <= 0.0f ||
      s_rangeReference <= 0.0f) {
    s_rangeGain = 1.0f;
    return;
  }
  s_rangeGain = ClampFloat(s_rangeFilteredScale / s_rangeReference,
                           s_rangeGainFar, s_rangeGainNear);
}

static void UpdateRangeScale(void) {
  uint32_t frameTick = g_LastFrameTick;
  if (frameTick == s_rangeLastFrameTick)
    return;
  s_rangeLastFrameTick = frameTick;
  s_rangeScaleCode = g_VisionScaleCode;
  s_rangeRawScale = DecodeRangeScale(s_rangeScaleCode);
  if (s_rangeRawScale <= 0.0f) {
    s_rangeFilteredScale = 0.0f;
    s_rangeGain = 1.0f;
    return;
  }
  if (s_rangeFilteredScale <= 0.0f) {
    s_rangeFilteredScale = s_rangeRawScale;
  } else {
    s_rangeFilteredScale += s_rangeFilterAlpha *
                            (s_rangeRawScale - s_rangeFilteredScale);
  }
  RecalculateRangeGain();
}

static float PanDelayToRate(uint8_t dir, uint32_t delayUs) {
  float stepsPerRev = (float)myGimbal.AxisPan.StepsPerRev *
                      myGimbal.AxisPan.GearRatio;
  if (delayUs == 0 || stepsPerRev <= 0.0f)
    return 0.0f;

  float rate = (1000000.0f / (float)delayUs) * 360.0f / stepsPerRev;
  return dir ? rate : -rate;
}

void VisualServo_ApplyPanRate(float visualRateDps) {
  uint32_t now = HAL_GetTick();
  uint32_t sampleTick = JY901S_GetLastUpdateMs();
  uint8_t imuFresh = 0;

  if (sampleTick != 0) {
    s_panImuAgeMs = now - sampleTick;
    imuFresh = (s_panImuAgeMs <= VS_PAN_FF_IMU_TIMEOUT_MS) ? 1u : 0u;
  } else {
    s_panImuAgeMs = 0xFFFFFFFFu;
  }

  // 同一控制周期可能先经过视觉再经过搜索，只更新一次陀螺滤波器。
  if (now != s_panGyroFilterTick) {
    s_panGyroFilterTick = now;
    float gyro = (s_panFeedforwardEnabled && imuFresh) ? jy901s_data.GyroZ : 0.0f;
    if (fabsf(gyro) < VS_PAN_FF_GYRO_DEADBAND)
      gyro = 0.0f;

    if (!s_panFeedforwardEnabled || !imuFresh) {
      s_panBaseGyroDps = 0.0f;
    } else {
      s_panBaseGyroDps +=
          VS_PAN_FF_FILTER_ALPHA * (gyro - s_panBaseGyroDps);
    }
  }

  s_panFeedforwardDps = s_panFeedforwardGain * s_panBaseGyroDps;
  float outputRate = ClampFloat(visualRateDps + s_panFeedforwardDps,
                                -VS_PAN_FF_MAX_RATE_DPS,
                                VS_PAN_FF_MAX_RATE_DPS);
  s_panOutputDps = outputRate;

  if (fabsf(outputRate) < VS_PAN_FF_STOP_RATE_DPS) {
    Stepper_StopVelocity(&myGimbal.AxisPan);
    s_panOutputDps = 0.0f;
    return;
  }

  float stepsPerRev = (float)myGimbal.AxisPan.StepsPerRev *
                      myGimbal.AxisPan.GearRatio;
  float stepRate = fabsf(outputRate) * stepsPerRev / 360.0f;
  if (stepRate <= 0.0f) {
    Stepper_StopVelocity(&myGimbal.AxisPan);
    s_panOutputDps = 0.0f;
    return;
  }

  uint32_t delayUs = (uint32_t)(1000000.0f / stepRate + 0.5f);
  Stepper_SetVelocity(&myGimbal.AxisPan, outputRate > 0.0f ? 1u : 0u,
                      delayUs);
}

void VisualServo_ApplyPanDelay(uint8_t dir, uint32_t delayUs) {
  VisualServo_ApplyPanRate(PanDelayToRate(dir, delayUs));
}

/**
 * @brief  单轴速度环控制 (v2: 自适应RAMP + 过零优化 + D项前馈)
 * @param  errPx: 像素误差 (有符号, 已滤波, 正=目标偏正方向)
 * @param  errDeriv: 误差导数 (dErr/dt, 用于前馈预测)
 * @param  curDelay: [输入输出] 当前延时状态
 * @param  velActive: [输入输出] 速度模式激活标志
 * @param  curDir: [输入输出] 当前方向
 * @param  axisMotor: 电机轴
 * @note   v2 优化点:
 *         - 自适应RAMP: 大误差(|err|>60) RAMP×3 快速响应; 小误差(<20) 快速制动
 *         - 过零快速通道: 过零时用 rampStep×4 快速通过零点 (而非重置到SPEED_MIN)
 *           消除"加速→过零→重置→再加速"的死循环
 *         - D项前馈: 误差导数等效为额外误差, 提前响应目标运动
 */
static void VelocityControlAxis(float errPx, float errDeriv, uint32_t *curDelay,
                                 uint8_t *velActive, uint8_t *curDir,
                                 Stepper_t *axisMotor, uint8_t driveMotor) {
  float absErr = fabsf(errPx);
  uint8_t circleMode = (g_AimMode == AIM_MODE_CIRCLE6);
  uint8_t coarseMode =
      (!circleMode && g_VisionControlMode == VISION_CTRL_COARSE);
  float deadzone = circleMode ? VS_CIRCLE_DEADZONE : g_VisualServo.DeadzonePx;
  uint32_t speedMin = circleMode ? VS_CIRCLE_SPEED_MIN
                                 : (coarseMode ? VS_COARSE_SPEED_MIN
                                               : VS_VEL_SPEED_MIN);
  uint32_t speedMax = circleMode ? VS_CIRCLE_SPEED_MAX
                                 : (coarseMode ? VS_COARSE_SPEED_MAX
                                               : VS_VEL_SPEED_MAX);
  uint32_t rampStep = circleMode ? VS_CIRCLE_RAMP_STEP
                                 : (coarseMode ? VS_COARSE_RAMP_STEP
                                               : VS_VEL_RAMP_STEP);
  float errFull = circleMode ? VS_CIRCLE_ERR_FULL
                             : (coarseMode ? VS_COARSE_ERR_FULL
                                           : VS_VEL_ERR_FULL);
  float startZone = circleMode ? deadzone : VS_VEL_START_ZONE;

  // D项前馈: 误差导数等效为额外误差, 同号叠加 (预测目标运动方向)
  // errDeriv>0 表示误差在增大(目标远离), 应加速追; <0 表示误差在减小, 提前减速
  float derivLimited =
      ClampFloat(errDeriv, -VS_VEL_DERIV_LIMIT, VS_VEL_DERIV_LIMIT);
  float errWithFeed = errPx + VS_VEL_DERIV_GAIN * derivLimited;
  float absErrEff = fabsf(errWithFeed);

  if (!circleMode && !coarseMode && s_rangeAdaptEnabled &&
      s_rangeGain != 1.0f && absErrEff > VS_ADAPT_BLEND_START_PX) {
    float blend = ClampFloat(
        (absErrEff - VS_ADAPT_BLEND_START_PX) /
            (VS_ADAPT_BLEND_END_PX - VS_ADAPT_BLEND_START_PX),
        0.0f, 1.0f);
    float effectiveGain = 1.0f + blend * (s_rangeGain - 1.0f);
    errFull /= effectiveGain;
  }

  // 启停滞回: 小误差内停止, 停止后需更大误差才重新启动, 避免边缘抖动。
  float activeZone = *velActive ? deadzone : startZone;
  if (absErrEff < activeZone && absErr < activeZone) {
    if (*velActive) {
      if (driveMotor)
        Stepper_StopVelocity(axisMotor);
      *velActive = 0;
      *curDelay = 0;
    }
    return;
  }

  // 方向: 由含前馈的有效误差决定 (前馈可能使有效误差变号, 这正是"提前换向")
  uint8_t dir = (errWithFeed >= 0.0f) ? 1 : 0;

  // 小误差过零通常是视觉噪声或机械过冲: 先停住, 不立刻反向追。
  float dirSwitchTh = circleMode ? (deadzone * 2.0f) : VS_VEL_DIR_SWITCH_TH;
  if (*velActive && *curDir != dir && absErrEff < dirSwitchTh) {
    if (driveMotor)
      Stepper_StopVelocity(axisMotor);
    *velActive = 0;
    *curDelay = 0;
    return;
  }

  // ---- 过零快速通道 (v2核心: 消除过零重置死循环) ----
  // 旧逻辑: 过零时把 delay 推到 speedMin(最慢)再慢慢加速 → 永远追不上动态目标
  // 新逻辑: 过零时用大 rampStep 快速通过零点, 保留速度幅值
  if (*velActive && *curDir != dir) {
    uint32_t fastRamp = rampStep * VS_VEL_ZERO_FAST;
    uint32_t slowed = *curDelay + fastRamp;
    if (slowed >= speedMin) {
      // 已减速到接近停止, 直接换向, 从中等速度起步 (而非最慢)
      *curDelay = speedMin / 2 + speedMax / 2;
    } else {
      *curDelay = slowed;
      if (driveMotor)
        Stepper_SetVelocity(axisMotor, *curDir, *curDelay);
      return;
    }
  }

  // ---- 自适应 RAMP (v2核心: 大误差快加速, 小误差慢减速) ----
  // 实测固定RAMP=400us 导致大误差(107px)需70ms才到极速, 动态目标追不上
  uint32_t adaptRamp;
  if (absErrEff > VS_VEL_RAMP_BOOST_TH) {
    adaptRamp = rampStep * VS_VEL_RAMP_BOOST;   // 大误差: 3x 快速响应
  } else if (absErrEff < VS_VEL_RAMP_BRAKE_TH) {
    adaptRamp = rampStep * VS_VEL_BRAKE_BOOST;  // 小误差: 快速减速抑制过冲
  } else {
    adaptRamp = rampStep;
  }

  // 目标延时 + 加速度限制 (用有效误差计算, 含前馈)
  uint32_t tgtDelay = MapErrorToDelay(absErrEff, speedMin, speedMax, errFull);
  uint32_t newDelay = RampDelay(*curDelay, tgtDelay, adaptRamp, speedMin);

  // 执行
  if (driveMotor)
    Stepper_SetVelocity(axisMotor, dir, newDelay);
  *curDelay = newDelay;
  *curDir = dir;
  *velActive = 1;
}

/* 导出函数 ------------------------------------------------------------*/

void VisualServo_Init(void) {
  // 速度环状态初始化
  g_VisualServo.CurDelayPan = 0;
  g_VisualServo.CurDelayTilt = 0;
  g_VisualServo.VelActivePan = 0;
  g_VisualServo.VelActiveTilt = 0;
  g_VisualServo.CurDirPan = 0;
  g_VisualServo.CurDirTilt = 0;

  // 死区 (速度环略大, 减少边缘振荡)
  g_VisualServo.DeadzonePx = VS_VEL_DEADZONE;

  // 状态
  g_VisualServo.ErrPixelX = 0.0f;
  g_VisualServo.ErrPixelY = 0.0f;
  g_VisualServo.RawErrX = 0.0f;
  g_VisualServo.RawErrY = 0.0f;
  g_VisualServo.PrevErrX = 0.0f;
  g_VisualServo.PrevErrY = 0.0f;
  g_VisualServo.TargetLost = 0;
  g_VisualServo.LostCounter = 0;

  s_panBaseGyroDps = 0.0f;
  s_panFeedforwardDps = 0.0f;
  s_panOutputDps = 0.0f;
  s_panImuAgeMs = 0xFFFFFFFFu;
  s_panGyroFilterTick = 0xFFFFFFFFu;
  VisualServo_ResetRangeAdaptDefaults();
}

void VisualServo_Update(uint16_t currentX, uint16_t currentY,
                        uint8_t targetLost) {
  UpdateRangeScale();

  // 1. 目标丢失: 停止视觉追踪，Pan仍保留底盘角速度前馈
  if (targetLost) {
    g_VisualServo.TargetLost = 1;
    g_VisualServo.LostCounter++;
    if (g_VisualServo.VelActivePan) {
      g_VisualServo.VelActivePan = 0;
      g_VisualServo.CurDelayPan = 0;
    }
    if (g_VisualServo.VelActiveTilt) {
      Stepper_StopVelocity(&myGimbal.AxisTilt);
      g_VisualServo.VelActiveTilt = 0;
      g_VisualServo.CurDelayTilt = 0;
    }
    g_VisualServo.ErrPixelX = 0.0f;
    g_VisualServo.ErrPixelY = 0.0f;
    g_VisualServo.RawErrX = 0.0f;
    g_VisualServo.RawErrY = 0.0f;
    g_VisualServo.PrevErrX = 0.0f;
    g_VisualServo.PrevErrY = 0.0f;
    // 视觉丢失时仅撤销视觉分量，底盘反向前馈仍继续工作。
    VisualServo_ApplyPanRate(0.0f);
    return;
  }

  // 2. 计算像素误差 (原始)
  float rawErrX = (float)currentX - VS_CENTER_X;
  float rawErrY = (float)currentY - VS_CENTER_Y;
  g_VisualServo.RawErrX = rawErrX;
  g_VisualServo.RawErrY = rawErrY;

  // 3. 从丢失恢复: 重置速度状态 (从静止起步, 避免突跳)
  if (g_VisualServo.TargetLost || g_VisualServo.LostCounter > 0) {
    g_VisualServo.TargetLost = 0;
    g_VisualServo.LostCounter = 0;
    g_VisualServo.CurDelayPan = 0;
    g_VisualServo.CurDelayTilt = 0;
    // 丢失恢复时重置滤波器 (用当前原始值初始化, 避免历史值导致突跳)
    g_VisualServo.ErrPixelX = rawErrX;
    g_VisualServo.ErrPixelY = rawErrY;
    g_VisualServo.PrevErrX = rawErrX;
    g_VisualServo.PrevErrY = rawErrY;
  }

  // 4. 误差低通滤波 (去像素噪声, 减少"小误差仍在转")
  //   filt = filt + alpha × (raw - filt)  一阶 IIR
  g_VisualServo.ErrPixelX += VS_VEL_FILTER_ALPHA * (rawErrX - g_VisualServo.ErrPixelX);
  g_VisualServo.ErrPixelY += VS_VEL_FILTER_ALPHA * (rawErrY - g_VisualServo.ErrPixelY);
  float errPixelX = g_VisualServo.ErrPixelX;
  float errPixelY = g_VisualServo.ErrPixelY;

  // 5. 计算误差导数 (dErr/dt, 每拍 = 每10ms)
  float derivX = errPixelX - g_VisualServo.PrevErrX;
  float derivY = errPixelY - g_VisualServo.PrevErrY;
  g_VisualServo.PrevErrX = errPixelX;
  g_VisualServo.PrevErrY = errPixelY;

  // 6. 速度环控制 (两轴独立, 传入滤波误差 + 导数前馈)
  // Pan: errPixelX>0(目标在右) → dir=1(右旋, 与GOTO正方向一致)
  //加-
  VelocityControlAxis(-errPixelX, -derivX, &g_VisualServo.CurDelayPan,
                      &g_VisualServo.VelActivePan, &g_VisualServo.CurDirPan,
                      &myGimbal.AxisPan, 0);

  float panVisualRate = 0.0f;
  if (g_VisualServo.VelActivePan && g_VisualServo.CurDelayPan > 0) {
    panVisualRate = PanDelayToRate(g_VisualServo.CurDirPan,
                                   g_VisualServo.CurDelayPan);
  }
  VisualServo_ApplyPanRate(panVisualRate);

  // Tilt: 图像Y向下增大, 目标在上方(errPixelY<0)需向上转(dir=1)
  //       所以 Tilt 对 errPixelY 取反 (与原PID的 errDegTilt=-errPixelY 一致)
  //最新改为+
  VelocityControlAxis(errPixelY, derivY, &g_VisualServo.CurDelayTilt,
                      &g_VisualServo.VelActiveTilt, &g_VisualServo.CurDirTilt,
                      &myGimbal.AxisTilt, 1);

  // 5. 诊断打印
  if (g_VisualServoDebug) {
    vsDbgFrameCnt++;
    if (vsDbgFrameCnt >= VSDBG_EVERY) {
      vsDbgFrameCnt = 0;
      uint32_t freqTilt = (g_VisualServo.CurDelayTilt > 0)
                              ? (1000000u / g_VisualServo.CurDelayTilt)
                              : 0;
      Shell_Printf("[VS] x=%u y=%u | ePx=%d ePy=%d | Pan: vis=%d ff=%d out=%d "
                   "age=%lums | Tilt: dly=%u frq=%luHz dir=%u act=%u\r\n",
                   currentX, currentY, (int)errPixelX, (int)errPixelY,
                   (int)panVisualRate, (int)s_panFeedforwardDps,
                   (int)s_panOutputDps, s_panImuAgeMs,
                   g_VisualServo.CurDelayTilt,
                   freqTilt, g_VisualServo.CurDirTilt,
                   g_VisualServo.VelActiveTilt);
    }
  }
}

void VisualServo_Reset(void) {
  Stepper_StopVelocity(&myGimbal.AxisPan);
  Stepper_StopVelocity(&myGimbal.AxisTilt);
  g_VisualServo.CurDelayPan = 0;
  g_VisualServo.CurDelayTilt = 0;
  g_VisualServo.VelActivePan = 0;
  g_VisualServo.VelActiveTilt = 0;
  g_VisualServo.ErrPixelX = 0.0f;
  g_VisualServo.ErrPixelY = 0.0f;
  g_VisualServo.RawErrX = 0.0f;
  g_VisualServo.RawErrY = 0.0f;
  g_VisualServo.PrevErrX = 0.0f;
  g_VisualServo.PrevErrY = 0.0f;
  g_VisualServo.TargetLost = 0;
  g_VisualServo.LostCounter = 0;
  s_panBaseGyroDps = 0.0f;
  s_panFeedforwardDps = 0.0f;
  s_panOutputDps = 0.0f;
  s_panGyroFilterTick = 0xFFFFFFFFu;
  s_rangeScaleCode = 0;
  s_rangeRawScale = 0.0f;
  s_rangeFilteredScale = 0.0f;
  s_rangeGain = 1.0f;
  s_rangeLastFrameTick = 0xFFFFFFFFu;
}

void VisualServo_SetPanFeedforwardEnabled(uint8_t enabled) {
  s_panFeedforwardEnabled = enabled ? 1u : 0u;
  if (!s_panFeedforwardEnabled) {
    s_panBaseGyroDps = 0.0f;
    s_panFeedforwardDps = 0.0f;
  }
}

uint8_t VisualServo_GetPanFeedforwardEnabled(void) {
  return s_panFeedforwardEnabled;
}

void VisualServo_SetPanFeedforwardGain(float gain) {
  s_panFeedforwardGain = ClampFloat(gain, -2.0f, 2.0f);
}

float VisualServo_GetPanFeedforwardGain(void) {
  return s_panFeedforwardGain;
}

float VisualServo_GetPanBaseGyroDps(void) { return s_panBaseGyroDps; }

float VisualServo_GetPanFeedforwardDps(void) { return s_panFeedforwardDps; }

float VisualServo_GetPanOutputDps(void) { return s_panOutputDps; }

uint32_t VisualServo_GetPanImuAgeMs(void) { return s_panImuAgeMs; }

void VisualServo_SetRangeAdaptEnabled(uint8_t enabled) {
  s_rangeAdaptEnabled = enabled ? 1u : 0u;
  RecalculateRangeGain();
}

uint8_t VisualServo_GetRangeAdaptEnabled(void) {
  return s_rangeAdaptEnabled;
}

uint8_t VisualServo_CalibrateRangeReference(void) {
  if (s_rangeFilteredScale <= 0.0f)
    return 0;
  s_rangeReference = s_rangeFilteredScale;
  RecalculateRangeGain();
  return 1;
}

uint8_t VisualServo_SetRangeReference(float scale) {
  if (scale < VS_ADAPT_SCALE_MIN || scale > VS_ADAPT_SCALE_MAX)
    return 0;
  s_rangeReference = scale;
  RecalculateRangeGain();
  return 1;
}

uint8_t VisualServo_SetRangeGainLimits(float farGain, float nearGain) {
  if (farGain < 0.25f || nearGain > 2.0f || farGain > nearGain)
    return 0;
  s_rangeGainFar = farGain;
  s_rangeGainNear = nearGain;
  RecalculateRangeGain();
  return 1;
}

uint8_t VisualServo_SetRangeFilterAlpha(float alpha) {
  if (alpha < 0.01f || alpha > 1.0f)
    return 0;
  s_rangeFilterAlpha = alpha;
  return 1;
}

void VisualServo_ResetRangeAdaptDefaults(void) {
  s_rangeAdaptEnabled = VS_ADAPT_DEFAULT_ENABLE;
  s_rangeScaleCode = 0;
  s_rangeRawScale = 0.0f;
  s_rangeFilteredScale = 0.0f;
  s_rangeReference = VS_ADAPT_DEFAULT_REFERENCE;
  s_rangeGainFar = VS_ADAPT_DEFAULT_GAIN_FAR;
  s_rangeGainNear = VS_ADAPT_DEFAULT_GAIN_NEAR;
  s_rangeFilterAlpha = VS_ADAPT_DEFAULT_ALPHA;
  s_rangeGain = 1.0f;
  s_rangeLastFrameTick = 0xFFFFFFFFu;
}

uint8_t VisualServo_GetRangeScaleCode(void) { return s_rangeScaleCode; }

float VisualServo_GetRangeRawScale(void) { return s_rangeRawScale; }

float VisualServo_GetRangeFilteredScale(void) {
  return s_rangeFilteredScale;
}

float VisualServo_GetRangeReference(void) { return s_rangeReference; }

float VisualServo_GetRangeGain(void) { return s_rangeGain; }

float VisualServo_GetRangeFarGain(void) { return s_rangeGainFar; }

float VisualServo_GetRangeNearGain(void) { return s_rangeGainNear; }

float VisualServo_GetRangeFilterAlpha(void) { return s_rangeFilterAlpha; }

float VisualServo_GetRangeDynamicErrFull(void) {
  return VS_VEL_ERR_FULL / s_rangeGain;
}

void VisualServo_SetPID(uint8_t axis, float kp, float ki, float kd) {
  // 速度环模式已弃用PID, 此函数保留为空实现以兼容Shell命令
  (void)axis;
  (void)kp;
  (void)ki;
  (void)kd;
}

void VisualServo_SetDeadzone(float deadzonePx) {
  g_VisualServo.DeadzonePx = deadzonePx;
}
