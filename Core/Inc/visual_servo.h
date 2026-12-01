/**
 * @file    visual_servo.h
 * @brief   视觉伺服 PID 控制模块
 * @details 实现基于图像坐标的 PID 闭环跟踪控制
 *          - 像素误差 → 角度误差转换
 *          - 增量式 PID 控制器
 *          - 死区过滤与输出限幅
 *          适配: MaixCAM2 (OS04D10 @ 640x480) → STM32 UART4
 */

#ifndef __VISUAL_SERVO_H
#define __VISUAL_SERVO_H

#include <stdint.h>

/* 相机参数 (MaixCAM2 OS04D10 @ 640x480, 官方套餐A镜头) ----------------*/
// 推理分辨率与 MaixCAM2 main.py 中 detector.input_width()/height() 一致
// 坐标范围: x∈[0,639], y∈[0,479]
#define VS_IMAGE_WIDTH 640.0f
#define VS_IMAGE_HEIGHT 480.0f
#define VS_CENTER_X 320.0f // 目标中心 X
#define VS_CENTER_Y 240.0f // 目标中心 Y

// 视场角 (官方套餐A, 可实测标定修正)
// 广角镜头边缘畸变较大, 线性 FOV/分辨率 近似仅在画面中心区域准确
// 如需更高精度: 用 GOTO 命令转动云台, 实测目标移出画面边缘时的角度差
#define VS_FOV_H 81.0f // 水平视场角 (度)
#define VS_FOV_V 51.0f // 垂直视场角 (度)

// 像素到角度转换系数 (度/像素)
#define VS_DEG_PER_PX_H (VS_FOV_H / VS_IMAGE_WIDTH)  // ≈ 0.1266
#define VS_DEG_PER_PX_V (VS_FOV_V / VS_IMAGE_HEIGHT) // ≈ 0.1063

// 目标丢失判定阈值 (连续丢失多少帧才确认丢失)
#define VS_LOST_THRESHOLD 4
// 长时间丢失阈值 (超过此时间才重置 PID 积分项)
#define VS_LONG_LOST_THRESHOLD 30

// 搜索模式最大搜索帧数 (超过后停止搜索)
#define VS_SEARCH_MAX_FRAMES 30

/* ==================== 速度环参数 (连续追踪模式) ====================
 * 替代原 PID 位置增量模式。误差线性映射到目标延时(速度)+加速度限制(ramp)
 * 原理: 误差大→延时小(转快), 误差小→延时大(转慢), 误差0→停
 *       每周期速度变化受 RAMP_STEP 限制, 防止阶跃失步
 */
#define VS_VEL_DEADZONE   10.0f   ///< 速度环停止死区(像素), 误差小于此则停
#define VS_VEL_START_ZONE 16.0f   ///< 速度环启动阈值(像素), 高于停止死区形成滞回
#define VS_VEL_SPEED_MIN  9000u   ///< 最慢延时(~111Hz), 降低靶心附近极限环
#define VS_VEL_SPEED_MAX  800u    ///< 最快延时(~1250Hz), 大误差连续加速
#define VS_VEL_RAMP_STEP  400u    ///< 每控制周期(10ms)延时变化上限(us)
#define VS_VEL_ERR_FULL  120.0f   ///< 误差≥此值时达最快速度(像素)  140-130-120

// A4 粗追踪参数: 直角转弯时目标横向速度会突增，粗追踪允许更快追赶；
// 精追踪仍使用上面的保守参数，避免激光在靶心附近振荡。
#define VS_COARSE_SPEED_MIN 5000u  ///< 最慢约200Hz
#define VS_COARSE_SPEED_MAX 800u   ///< 最快约1250Hz，约140.6度/秒
#define VS_COARSE_RAMP_STEP 500u
#define VS_COARSE_ERR_FULL  120.0f

// 画圆模式参数: 更小死区、更慢速度，优先轨迹贴合
#define VS_CIRCLE_DEADZONE   3.0f
#define VS_CIRCLE_SPEED_MIN  6000u  ///< 约167Hz
#define VS_CIRCLE_SPEED_MAX  1800u  ///< 约556Hz
#define VS_CIRCLE_RAMP_STEP  250u
#define VS_CIRCLE_ERR_FULL  120.0f

/* ==================== 追踪增强参数 (v2, 基于实测数据优化) ====================
 * 数据诊断(170条VSDEBUG): 过零70次/170点(≈1Hz振荡), 小误差仍在转34%,
 * 大误差(107px)速度仅470Hz(应≈800Hz). 三大根因对应的优化:
 *   1. 误差滤波: 去像素噪声, 减少"小误差仍在转" (34%→目标<10%)
 *   2. 自适应RAMP: 大误差快加速(3x), 小误差慢减速; 固定RAMP导致70ms才到极速
 *   3. 误差导数前馈(D项): 预测目标运动, 减少追踪滞后
 *   4. 过零优化: 过零不重置到最慢, 快速通道换向(消除加速-过零-重置死循环)
 */
#define VS_VEL_FILTER_ALPHA  0.35f   ///< 误差低通滤波系数 (0~1, 越小越平滑)
#define VS_VEL_DERIV_GAIN    0.08f   ///< 误差导数(前馈)增益, 低增益避免放大视觉跳点
#define VS_VEL_DERIV_LIMIT   45.0f   ///< 单周期导数限幅(px/10ms), 抑制误检尖峰
#define VS_VEL_DIR_SWITCH_TH 18.0f   ///< 小误差过零先停, 不立即反向追噪声
#define VS_VEL_RAMP_BOOST_TH 60.0f   ///< 误差>此值时 RAMP 加速 (px)
#define VS_VEL_RAMP_BOOST    3u      ///< 大误差 RAMP 倍数 (3x = 23ms到极速)
#define VS_VEL_RAMP_BRAKE_TH 20.0f   ///< 误差<此值时 RAMP 减速 (px), 平滑收敛
#define VS_VEL_BRAKE_BOOST    4u      ///< 小误差制动斜率倍数，尽快卸掉高速
#define VS_VEL_ZERO_FAST     4u      ///< 过零快速通道: rampStep × 此数快速过零

/* ==================== Pan底盘角速度前馈（第一阶段） ==================== */
#define VS_PAN_FF_DEFAULT_ENABLE 1u
#define VS_PAN_FF_DEFAULT_GAIN (-1.0f) ///< 正底盘GyroZ默认对应负Pan速度
#define VS_PAN_FF_GYRO_DEADBAND 0.8f  ///< 底盘静止噪声死区(deg/s)
#define VS_PAN_FF_FILTER_ALPHA 0.45f  ///< GyroZ低通系数，100Hz调用
#define VS_PAN_FF_IMU_TIMEOUT_MS 30u  ///< 超时后立即撤销前馈
#define VS_PAN_FF_MAX_RATE_DPS 140.0f ///< 最终Pan速度限幅
#define VS_PAN_FF_STOP_RATE_DPS 0.8f  ///< 低于该速度停止发脉冲

/* ==================== A4尺度自适应速度映射 ====================
 * Maix将sqrt(YOLO框面积/画面面积)量化到FLAGS bit3..7。
 * 自适应仅作用于FINE的误差-速度映射，不改变死区、启停滞回和最高速度。
 */
#define VS_ADAPT_DEFAULT_ENABLE       1u
#define VS_ADAPT_SCALE_CODE_MAX       31u
#define VS_ADAPT_SCALE_MIN            0.04f
#define VS_ADAPT_SCALE_MAX            0.65f
#define VS_ADAPT_DEFAULT_REFERENCE    0.30f
#define VS_ADAPT_DEFAULT_GAIN_FAR     1.00f
#define VS_ADAPT_DEFAULT_GAIN_NEAR    1.25f
#define VS_ADAPT_DEFAULT_ALPHA        0.15f
#define VS_ADAPT_BLEND_START_PX       20.0f
#define VS_ADAPT_BLEND_END_PX         60.0f

/**
 * @brief PID 控制器结构体
 */
typedef struct {
  float Kp; ///< 比例系数
  float Ki; ///< 积分系数
  float Kd; ///< 微分系数

  float Integral;  ///< 积分累积值
  float PrevError; ///< 上次误差 (用于微分)

  float IntegralLimit; ///< 积分限幅 (度)
  float OutputLimit;   ///< 输出限幅 (度/帧)
} PID_t;

/**
 * @brief 视觉伺服控制器结构体 (速度环模式)
 */
typedef struct {
  // 速度环当前状态 (每轴)
  uint32_t CurDelayPan;  ///< Pan 当前延时(速度), 越小越快, 0=停止
  uint32_t CurDelayTilt; ///< Tilt 当前延时(速度)
  uint8_t VelActivePan;  ///< Pan 速度模式激活标志
  uint8_t VelActiveTilt; ///< Tilt 速度模式激活标志
  uint8_t CurDirPan;     ///< Pan 当前方向
  uint8_t CurDirTilt;    ///< Tilt 当前方向

  float DeadzonePx; ///< 死区 (像素)

  // 当前像素误差 (调试显示)
  float ErrPixelX; ///< X方向像素误差 (滤波后)
  float ErrPixelY; ///< Y方向像素误差 (滤波后)

  // 误差历史 (用于滤波和导数计算, v2增强)
  float RawErrX;    ///< 原始(未滤波) X 误差
  float RawErrY;    ///< 原始(未滤波) Y 误差
  float PrevErrX;   ///< 上一拍滤波后误差 X (导数用)
  float PrevErrY;   ///< 上一拍滤波后误差 Y (导数用)

  uint8_t TargetLost;   ///< 目标丢失标志
  uint32_t LostCounter; ///< 连续丢失帧数
} VisualServo_t;

/* 导出变量 ------------------------------------------------------------*/
extern VisualServo_t g_VisualServo;
extern uint8_t g_VisualServoDebug; ///< 视觉伺服实时诊断打印开关 (1=开)

/* 函数接口 ------------------------------------------------------------*/

/**
 * @brief  初始化视觉伺服控制器
 * @note   设置默认 PID 参数和死区值
 */
void VisualServo_Init(void);

/**
 * @brief  更新视觉伺服控制
 * @param  currentX: 当前物体 X 坐标 (像素)
 * @param  currentY: 当前物体 Y 坐标 (像素)
 * @param  targetLost: 目标是否丢失 (1=丢失, 0=正常)
 * @note   调用此函数后，云台会自动向目标位置移动
 */
void VisualServo_Update(uint16_t currentX, uint16_t currentY,
                        uint8_t targetLost);

/**
 * @brief  重置 PID 控制器状态
 * @note   清除积分项和历史误差，用于目标重新捕获时
 */
void VisualServo_Reset(void);

/**
 * @brief  设置 PID 参数
 * @param  axis: 0=Pan, 1=Tilt
 * @param  kp: 比例系数
 * @param  ki: 积分系数
 * @param  kd: 微分系数
 */
void VisualServo_SetPID(uint8_t axis, float kp, float ki, float kd);

/**
 * @brief  设置死区
 * @param  deadzonePx: 死区大小 (像素)
 */
void VisualServo_SetDeadzone(float deadzonePx);

/**
 * @brief  应用Pan视觉/搜索速度，并自动叠加JY901S底盘角速度前馈
 * @param  visualRateDps: 不含前馈的有符号Pan速度(deg/s)
 */
void VisualServo_ApplyPanRate(float visualRateDps);

/**
 * @brief  将Pan方向/步进延时转换为角速度后应用前馈
 */
void VisualServo_ApplyPanDelay(uint8_t dir, uint32_t delayUs);

void VisualServo_SetPanFeedforwardEnabled(uint8_t enabled);
uint8_t VisualServo_GetPanFeedforwardEnabled(void);
void VisualServo_SetPanFeedforwardGain(float gain);
float VisualServo_GetPanFeedforwardGain(void);
float VisualServo_GetPanBaseGyroDps(void);
float VisualServo_GetPanFeedforwardDps(void);
float VisualServo_GetPanOutputDps(void);
uint32_t VisualServo_GetPanImuAgeMs(void);

void VisualServo_SetRangeAdaptEnabled(uint8_t enabled);
uint8_t VisualServo_GetRangeAdaptEnabled(void);
uint8_t VisualServo_CalibrateRangeReference(void);
uint8_t VisualServo_SetRangeReference(float scale);
uint8_t VisualServo_SetRangeGainLimits(float farGain, float nearGain);
uint8_t VisualServo_SetRangeFilterAlpha(float alpha);
void VisualServo_ResetRangeAdaptDefaults(void);
uint8_t VisualServo_GetRangeScaleCode(void);
float VisualServo_GetRangeRawScale(void);
float VisualServo_GetRangeFilteredScale(void);
float VisualServo_GetRangeReference(void);
float VisualServo_GetRangeGain(void);
float VisualServo_GetRangeFarGain(void);
float VisualServo_GetRangeNearGain(void);
float VisualServo_GetRangeFilterAlpha(void);
float VisualServo_GetRangeDynamicErrFull(void);

#endif /* __VISUAL_SERVO_H */
