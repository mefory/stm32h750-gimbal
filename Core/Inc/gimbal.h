/**
 * @file    gimbal.h
 * @brief   两轴云台控制模块
 * @details 实现Pan-Tilt两轴云台的点对点运动控制
 *          - 支持S型速度曲线平滑运动
 *          - 非阻塞异步运动控制
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __GIMBAL_H
#define __GIMBAL_H

#include "stepper.h"

/* 视觉数据缓存 (数据流与控制环解耦, 详见 gimbal.c) -------------*/
extern volatile uint16_t g_VisionX;  ///< 最新目标 X 像素坐标
extern volatile uint16_t g_VisionY;  ///< 最新目标 Y 像素坐标
extern volatile uint8_t g_VisionLost; ///< 目标丢失标志 (1=丢失)
extern volatile uint8_t g_VisionSeq;  ///< 最新 0xAA 视觉包序号
extern volatile uint8_t g_VisionFlags; ///< 最新 0xAA 视觉包 flags 原值
extern volatile uint8_t g_VisionScaleCode; ///< FLAGS bit3..7 A4尺度码

typedef enum {
  VISION_CTRL_FINE = 0,
  VISION_CTRL_HOLD = 1,
  VISION_CTRL_COARSE = 2,
} VisionControlMode_t;

extern volatile VisionControlMode_t g_VisionControlMode;

/**
 * @brief 追踪模式状态机 (由串口帧类型自动驱动)
 *  - 收到 0xAA 帧(靶心坐标) → TRACK_MODE_TARGET
 *  - 收到 0xBB 帧(圆圈航点) → TRACK_MODE_CIRCLE
 *  执行层(速度环)不区分模式，统一用 g_VisionX/Y 追踪
 */
typedef enum {
  TRACK_MODE_IDLE = 0,  ///< 无有效数据
  TRACK_MODE_TARGET,    ///< 靶心追踪 (0xAA 帧)
  TRACK_MODE_CIRCLE     ///< 画圆 (0xBB 帧)
} TrackMode_t;

extern volatile TrackMode_t g_TrackMode;       ///< 当前追踪模式
extern volatile uint32_t g_LastFrameTick;      ///< 最后一次收到有效帧的时间(ms)
extern volatile uint8_t g_CircleId;            ///< 当前画圆的圈号(0-4)
extern volatile uint16_t g_WaypointIdx;        ///< 当前航点序号
extern volatile uint32_t g_CircleFrameCounter; ///< 已接收的有效0xBB帧计数

/**
 * @brief 用户选择的瞄准任务模式 (由按键切换, 并同步给 MaixCAM2)
 */
typedef enum {
  AIM_MODE_SEARCH = 0,  ///< 丢失/寻找目标
  AIM_MODE_CENTER,      ///< 追踪靶心
  AIM_MODE_CIRCLE6      ///< 同步画半径6cm圆
} AimMode_t;

extern volatile AimMode_t g_AimMode;           ///< 当前瞄准任务模式

/**
 * @brief  请求切换瞄准任务模式并同步给 MaixCAM2
 * @param  mode: 目标瞄准模式
 * @return 1=成功, 0=非法模式
 */
uint8_t AimMode_Set(AimMode_t mode);

/**
 * @brief 二维角度坐标
 */
typedef struct {
  float pan;  ///< 水平角度（度）
  float tilt; ///< 俯仰角度（度）
} Point2D_t;

/**
 * @brief 云台控制结构体
 */
typedef struct {
  Stepper_t AxisPan;    ///< 水平轴电机
  Stepper_t AxisTilt;   ///< 俯仰轴电机
  Point2D_t CurrentPos; ///< 当前位置（度）
  uint8_t UseSCurve;    ///< 是否使用S曲线（1=是, 0=恒速）
} Gimbal_t;

/**
 * @brief  初始化云台系统
 * @param  gimbal: 云台结构体指针
 * @note   使能两个轴电机，初始位置设为(0, 0)
 */
void Gimbal_Init(Gimbal_t *gimbal);

/**
 * @brief  移动云台到目标位置（非阻塞）
 * @param  gimbal: 云台结构体指针
 * @param  target: 目标角度（度）
 * @note   两轴同时运动，S曲线平滑加减速
 */
void Gimbal_Control(Gimbal_t *gimbal, Point2D_t target);

/**
 * @brief  设置当前位置为原点
 * @param  gimbal: 云台结构体指针
 * @note   将当前位置重置为(0, 0)，用于建立坐标参考
 */
void Gimbal_SetHome(Gimbal_t *gimbal);

/**
 * @brief  停止云台运动并根据剩余步数修正当前位置
 * @param  gimbal: 云台结构体指针
 */
void Gimbal_Stop(Gimbal_t *gimbal);

/**
 * @brief  视觉伺服专用追踪运动
 * @param  gimbal: 云台结构体指针
 * @param  panDelta: Pan轴增量角度
 * @param  tiltDelta: Tilt轴增量角度
 * @note   小角度使用恒定高速运动，大角度自动切换S曲线
 */
void Gimbal_Track(Gimbal_t *gimbal, float panDelta, float tiltDelta);

/**
 * @brief  处理视觉数据包
 * @param  gimbal: 云台结构体指针
 * @param  data: 数据包指针
 * @param  len: 数据包长度 (9=0xAA 靶心帧, 10=0xBB 圆圈航点帧)
 */
void Gimbal_ProcessPacket(Gimbal_t *gimbal, uint8_t *data, uint8_t len);

#endif /* __GIMBAL_H */
