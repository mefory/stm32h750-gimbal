/**
 * @file    gimbal.c
 * @brief   两轴云台控制实现
 * @details 实现Pan-Tilt两轴云台的点对点运动控制
 *          - 角度到步数的转换
 *          - 两轴独立运动调度
 *          - 开环位置跟踪
 */

#include "gimbal.h"
#include "visual_servo.h"
#include <math.h>
#include <stdlib.h>

/* 全局变量 ------------------------------------------------------------*/
/// 视觉数据缓存 (数据流与控制环解耦)
/// Gimbal_ProcessPacket 只更新此缓存, 由 main 主循环按固定周期消费
/// 作用: 丢帧时保持上一帧坐标, 控制环继续运行, 电机不断流
volatile uint16_t g_VisionX = 320;     ///< 最新目标 X (初始=中心)
volatile uint16_t g_VisionY = 240;     ///< 最新目标 Y (初始=中心)
volatile uint8_t g_VisionLost = 1;     ///< 目标丢失标志 (初始=丢失, 开机无数据)
volatile uint8_t g_VisionSeq = 0;      ///< 最新 0xAA 视觉包序号
volatile uint8_t g_VisionFlags = 0x01; ///< 最新 0xAA 视觉包 flags 原值
volatile uint8_t g_VisionScaleCode = 0; ///< FLAGS bit3..7 A4尺度码
volatile VisionControlMode_t g_VisionControlMode = VISION_CTRL_COARSE;

/// 追踪模式状态机 (帧类型自动驱动)
volatile TrackMode_t g_TrackMode = TRACK_MODE_IDLE;
volatile uint32_t g_LastFrameTick = 0;   ///< 最后有效帧时间 (HAL_GetTick)
volatile uint8_t g_CircleId = 0;         ///< 当前画圆圈号
volatile uint16_t g_WaypointIdx = 0;     ///< 当前航点序号
volatile uint32_t g_CircleFrameCounter = 0; ///< 有效0xBB帧累计计数
volatile AimMode_t g_AimMode = AIM_MODE_CENTER; ///< 默认追踪靶心

/* 私有宏定义 -----------------------------------------------------------*/
// 注: 视觉伺服原"恒速突启"模式已废弃(导致抖动/失步)，统一改用S曲线
// VS_FAST_DELAY_US / VS_SMALL_STEP_THRESHOLD 已移除

/**
 * @brief  初始化云台系统
 */
void Gimbal_Init(Gimbal_t *gimbal) {
  // 初始化两轴电机
  Stepper_Init(&gimbal->AxisPan);
  Stepper_Init(&gimbal->AxisTilt);

  // 设置 16 细分 (MS1=1, MS2=1) -> 3200 步/圈
  Stepper_SetMicrostep(&gimbal->AxisPan, 1, 1);
  Stepper_SetMicrostep(&gimbal->AxisTilt, 1, 1);

  // 使能电机
  Stepper_Enable(&gimbal->AxisPan, 1);
  Stepper_Enable(&gimbal->AxisTilt, 1);

  // 初始位置设为原点
  gimbal->CurrentPos.pan = 0.0f;
  gimbal->CurrentPos.tilt = 0.0f;

  // 默认使用S曲线
  gimbal->UseSCurve = 1;
}

/**
 * @brief  设置当前位置为原点
 */
void Gimbal_SetHome(Gimbal_t *gimbal) {
  gimbal->CurrentPos.pan = 0.0f;
  gimbal->CurrentPos.tilt = 0.0f;
}

// 视觉伺服参数已移至 visual_servo.h

/**
 * @brief  辅助函数：步数转角度
 */
static float StepsToAngle(Stepper_t *stepper, uint32_t steps) {
  if (stepper->StepsPerRev == 0 || stepper->GearRatio == 0)
    return 0.0f;
  return ((float)steps * 360.0f) / (stepper->StepsPerRev * stepper->GearRatio);
}

/**
 * @brief  停止云台运动并根据剩余步数修正当前位置
 */
void Gimbal_Stop(Gimbal_t *gimbal) {
  uint32_t remPan = 0, remTilt = 0;
  uint8_t dirPan = 0, dirTilt = 0;

  // 停止并获取剩余步数
  Stepper_Stop(&gimbal->AxisPan, &remPan, &dirPan);
  Stepper_Stop(&gimbal->AxisTilt, &remTilt, &dirTilt);

  // 修正 Pan 轴位置
  if (remPan > 0) {
    float angleCorrection = StepsToAngle(&gimbal->AxisPan, remPan);
    // CurrentPos 是原定的目标点
    // 如果原方向是正(1)，说明我们在目标点之前停下 -> 真实位置 = 目标 - 修正量
    // 如果原方向是负(0)，说明我们在目标点之前停下 -> 真实位置 = 目标 + 修正量
    if (dirPan == 1)
      gimbal->CurrentPos.pan -= angleCorrection;
    else
      gimbal->CurrentPos.pan += angleCorrection;
  }

  // 修正 Tilt 轴位置
  if (remTilt > 0) {
    float angleCorrection = StepsToAngle(&gimbal->AxisTilt, remTilt);
    if (dirTilt == 1)
      gimbal->CurrentPos.tilt -= angleCorrection;
    else
      gimbal->CurrentPos.tilt += angleCorrection;
  }
}

/**
 * @brief  处理视觉数据包 (双协议: 0xAA 靶心 / 0xBB 画圆航点)
 * @details
 *   0xAA 靶心帧 (9字节): [0xAA, X_H, X_L, Y_H, Y_L, SEQ, FLAGS, CSUM, 0x55]
 *     - FLAGS: bit0=丢失, bit1..2=控制模式, bit3..7=A4尺度码
 *     - (X,Y): 靶心像素坐标, CSUM = bytes[1..6] XOR
 *     - → g_TrackMode = TRACK_MODE_TARGET
 *
 *   0xBB 画圆帧 (10字节): [0xBB, CIRCLE_ID, WP_H, WP_L, X_H, X_L, Y_H, Y_L, CSUM, 0x55]
 *     - CIRCLE_ID: 圈号 0-4 (对应 2/4/6/8/10cm)
 *     - WP: 航点序号, (X,Y): 航点绝对像素坐标
 *     - CSUM = bytes[1..7] XOR
 *     - → g_TrackMode = TRACK_MODE_CIRCLE
 *
 *   两种帧都更新 g_VisionX/Y, 速度环统一追踪 (不区分模式)
 */
void Gimbal_ProcessPacket(Gimbal_t *gimbal, uint8_t *data, uint8_t len) {
  (void)gimbal;

  if (len == 0 || data == NULL)
    return;

  // ---------- 0xAA 靶心帧 (9字节) ----------
  if (data[0] == 0xAA && len == 9 && data[8] == 0x55) {
    uint8_t csum = data[1] ^ data[2] ^ data[3] ^ data[4] ^ data[5] ^ data[6];
    if (csum != data[7])
      return;

    uint16_t x = (data[1] << 8) | data[2];
    uint16_t y = (data[3] << 8) | data[4];
    g_VisionSeq = data[5];
    g_VisionFlags = data[6];
    g_VisionScaleCode = (data[6] >> 3) & 0x1F;
    uint8_t targetLost = (data[6] & 0x01);
    uint8_t controlMode = (data[6] >> 1) & 0x03;
    g_VisionControlMode =
        (controlMode <= VISION_CTRL_COARSE)
            ? (VisionControlMode_t)controlMode
            : VISION_CTRL_COARSE;

    g_LastFrameTick = HAL_GetTick();
    if (targetLost || (x == 0xFFFF && y == 0xFFFF)) {
      g_VisionLost = 1;
      g_TrackMode = TRACK_MODE_IDLE;
      return;
    }
    g_VisionX = x;
    g_VisionY = y;
    g_VisionLost = 0;
    g_TrackMode = TRACK_MODE_TARGET;
    return;
  }

  // ---------- 0xBB 画圆航点帧 (10字节) ----------
  if (data[0] == 0xBB && len == 10 && data[9] == 0x55) {
    uint8_t csum = data[1] ^ data[2] ^ data[3] ^ data[4] ^ data[5] ^ data[6] ^ data[7];
    if (csum != data[8])
      return;

    g_CircleId = data[1];
    g_WaypointIdx = (data[2] << 8) | data[3];
    g_CircleFrameCounter++;
    g_VisionSeq = (uint8_t)(g_WaypointIdx & 0xFF);
    g_VisionFlags = 0;
    g_VisionScaleCode = 0;
    g_VisionControlMode = VISION_CTRL_FINE;
    uint16_t x = (data[4] << 8) | data[5];
    uint16_t y = (data[6] << 8) | data[7];

    // 航点坐标作为"移动目标"喂给速度环
    g_VisionX = x;
    g_VisionY = y;
    g_VisionLost = 0;
    g_TrackMode = TRACK_MODE_CIRCLE;
    g_LastFrameTick = HAL_GetTick();
    return;
  }

  // 未知包类型: 忽略
}

/**
 * @brief  角度转步数（内部函数）
 * @param  stepper: 电机配置
 * @param  angle: 绝对角度值（度）
 * @return 需要的步数
 * @note   使用四舍五入而非截断,减少小角度累积误差
 *         原 (uint32_t) 转换向零截断,0.3° 会从 2.67 步截成 2 步;
 *         四舍五入后 0.3° → 3 步,更接近真实值
 *         <0.1125°(单步分辨率)仍归零,这是机械量化极限
 */
static uint32_t AngleToSteps(Stepper_t *stepper, float angle) {
  float steps = (fabs(angle) / 360.0f) * stepper->StepsPerRev *
                stepper->GearRatio;
  return (uint32_t)(steps + 0.5f);
}

/**
 * @brief  移动云台到目标位置（非阻塞）
 * @note   两轴独立调度，互不阻塞
 *         位置跟踪采用乐观更新策略
 */
void Gimbal_Control(Gimbal_t *gimbal, Point2D_t target) {
  // 计算角度差值
  float deltaPan = target.pan - gimbal->CurrentPos.pan;
  float deltaTilt = target.tilt - gimbal->CurrentPos.tilt;

  // 确定运动方向
  uint8_t dirPan = (deltaPan >= 0) ? 1 : 0;
  uint8_t dirTilt = (deltaTilt >= 0) ? 1 : 0;

  // 计算所需步数
  uint32_t stepsPan = AngleToSteps(&gimbal->AxisPan, deltaPan);
  uint32_t stepsTilt = AngleToSteps(&gimbal->AxisTilt, deltaTilt);

  // 水平轴运动
  if (stepsPan > 0) {
    if (!Stepper_IsBusy(&gimbal->AxisPan)) {
      Stepper_MoveAsync(&gimbal->AxisPan, dirPan, stepsPan, gimbal->UseSCurve,
                        0);
      // 乐观更新位置
      gimbal->CurrentPos.pan = target.pan;
    }
  }

  // 俯仰轴运动
  if (stepsTilt > 0) {
    if (!Stepper_IsBusy(&gimbal->AxisTilt)) {
      Stepper_MoveAsync(&gimbal->AxisTilt, dirTilt, stepsTilt,
                        gimbal->UseSCurve, 0);
      // 乐观更新位置
      gimbal->CurrentPos.tilt = target.tilt;
    }
  }
}

/**
 * @brief  视觉伺服专用追踪运动 [已废弃 - 改用速度环]
 * @note   视觉追踪已切换为速度环模式(Stepper_SetVelocity),
 *         由 VisualServo_Update 直接调用速度API, 不再经过此函数。
 *         保留此函数为空实现以兼容旧接口声明。
 */
void Gimbal_Track(Gimbal_t *gimbal, float panDelta, float tiltDelta) {
  (void)gimbal;
  (void)panDelta;
  (void)tiltDelta;
  // 速度环模式: 无操作 (追踪由 VisualServo_Update → Stepper_SetVelocity 完成)
}
