/**
 * @file    stepper.h
 * @brief   步进电机驱动模块 - S型加减速控制
 * @details 使用TIM3/TIM4单脉冲定时器事件驱动非阻塞步进控制，支持S型速度曲线
 *          适用于两轴云台系统（Pan/Tilt）
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __STEPPER_H
#define __STEPPER_H

#include "main.h"
#include "scurve.h"

#define STEPPER_TIMER_COUNTER_HZ 1000000UL
#define STEPPER_PULSE_WIDTH_US 2UL
#define STEPPER_MIN_PERIOD_US 4UL
#define STEPPER_MAX_PERIOD_US 65536UL

/**
 * @brief 步进电机配置结构体
 */
typedef struct {
  // GPIO引脚配置（Dir/En仍使用GPIO，Step由PWM生成）
  GPIO_TypeDef *StepPort; ///< 步进信号端口（已废弃，改用PWM）
  uint16_t StepPin;       ///< 步进信号引脚（已废弃，改用PWM）
  GPIO_TypeDef *DirPort;  ///< 方向信号端口
  uint16_t DirPin;        ///< 方向信号引脚
  GPIO_TypeDef *EnPort;   ///< 使能信号端口（可为NULL）
  uint16_t EnPin;         ///< 使能信号引脚
  GPIO_TypeDef *Ms1Port;  ///< 细分选择位1端口（可为NULL）
  uint16_t Ms1Pin;        ///< 细分选择位1引脚
  GPIO_TypeDef *Ms2Port;  ///< 细分选择位2端口（可为NULL）
  uint16_t Ms2Pin;        ///< 细分选择位2引脚

  // PWM脉冲配置（硬件定时器生成Step脉冲）
  TIM_HandleTypeDef *htim; ///< PWM定时器句柄
  uint32_t TimChannel;     ///< PWM通道 (TIM_CHANNEL_1/2/3/4)

  // 机械参数
  uint32_t StepsPerRev; ///< 每圈步数 = 200 × 细分倍数
  float GearRatio;      ///< 减速比（1.0为直驱）
  uint8_t ReverseDir;   ///< 方向反转标志（1为反转）

  // S型曲线参数
  uint32_t MinSpeedDelay; ///< 最小延时（微秒）= 最高速度
  uint32_t MaxSpeedDelay; ///< 最大延时（微秒）= 起止速度
  uint32_t AccelSteps;    ///< 加速段步数
} Stepper_t;

/**
 * @brief  初始化步进电机GPIO状态
 * @param  stepper: 步进电机配置结构体指针
 * @note   默认禁用电机，引脚置低电平
 */
void Stepper_Init(Stepper_t *stepper);

/**
 * @brief  使能或禁用步进电机驱动
 * @param  stepper: 步进电机配置结构体指针
 * @param  enable: 1=使能, 0=禁用
 * @note   TMC2208等驱动的EN引脚通常为低电平有效
 */
void Stepper_Enable(Stepper_t *stepper, uint8_t enable);

/**
 * @brief  设置步进电机细分（TMC2209 MS1/MS2 引脚电平）
 * @param  stepper: 步进电机配置结构体指针
 * @param  ms1: MS1 引脚电平 (0 或 1)
 * @param  ms2: MS2 引脚电平 (0 或 1)
 * @note   TMC2209 引脚模式细分真值表：
 *         MS2=0,MS1=0 -> 8细分  (1600步/圈)
 *         MS2=0,MS1=1 -> 32细分 (6400步/圈)
 *         MS2=1,MS1=0 -> 64细分 (12800步/圈)
 *         MS2=1,MS1=1 -> 16细分 (3200步/圈)
 * @note   若 Ms1Port/Ms2Port 为 NULL 则跳过对应引脚设置（兼容无MS引脚驱动器）
 */
void Stepper_SetMicrostep(Stepper_t *stepper, uint8_t ms1, uint8_t ms2);

/* ==================== 非阻塞异步API ====================
 * 注: 阻塞式 API (Stepper_Step_Single / Stepper_Step / Stepper_Step_SCurve)
 * 已移除。系统统一使用异步 API,由各轴 PWM 定时器更新中断驱动。
 */

/**
 * @brief  调度异步运动（非阻塞）
 * @param  stepper: 步进电机配置结构体指针
 * @param  dir: 方向（1=正向, 0=反向）
 * @param  steps: 步数
 * @param  use_scurve: 是否使用S曲线（1=是, 0=恒速）
 * @param  fixed_delay_us: 恒速模式下的延时 (us, 0=使用MaxSpeedDelay)
 * @retval 0=成功调度, -1=失败（电机忙或参数错误）
 * @note   首个脉冲立即启动，后续脉冲由对应 TIM3/TIM4 更新事件调度
 */
int Stepper_MoveAsync(Stepper_t *stepper, uint8_t dir, uint32_t steps,
                      uint8_t use_scurve, uint32_t fixed_delay_us);

/**
 * @brief  步进电机定时器更新中断处理
 * @param  htim: 产生更新事件的 TIM3/TIM4 句柄
 * @note   仅在实际脉冲周期结束时调用，不再使用固定100kHz轮询
 */
void Stepper_TimerIRQHandler(TIM_HandleTypeDef *htim);

/**
 * @brief  查询电机是否正在运动
 * @param  stepper: 步进电机配置结构体指针
 * @retval 1=忙, 0=空闲
 */
int Stepper_IsBusy(Stepper_t *stepper);

/**
 * @brief  强行停止步进电机并返回剩余步数
 * @param  stepper: 步进电机配置结构体指针
 * @param  remainingSteps: [输出] 剩余未走的步数
 * @param  dir: [输出] 停止时的运动方向
 * @note   用于运动中途变速或反向前的紧急停止
 */
void Stepper_Stop(Stepper_t *stepper, uint32_t *remainingSteps, uint8_t *dir);

/* ==================== 速度模式 API (连续转动) ====================
 * 位置模式(MoveAsync)走点到点S曲线，适合GOTO定位
 * 速度模式(SetVelocity)持续转动，适合视觉追踪
 * 两套互斥：位置模式忙时SetVelocity返回-1不抢占；反之亦然
 */

/**
 * @brief  启动或更新速度模式运动（连续转动）
 * @param  stepper: 电机配置
 * @param  dir: 方向 (1=正, 0=反)
 * @param  delay_us: 步进延时(微秒)，越小越快。建议 1200~4000us
 * @retval 0=成功, -1=失败(电机在位置模式忙，被GOTO占用)
 * @note   若电机空闲→启动速度模式；若已在速度模式→动态改速度(不重启)
 *         速度变化由调用方做加速度限制(ramp)，本函数立即生效
 */
int Stepper_SetVelocity(Stepper_t *stepper, uint8_t dir, uint32_t delay_us);

/**
 * @brief  停止速度模式运动
 * @note   清除速度模式标志，电机停止。位置模式不受影响
 */
void Stepper_StopVelocity(Stepper_t *stepper);

/**
 * @brief  查询电机是否在速度模式
 * @retval 1=速度模式(连续转动中), 0=位置模式或空闲
 */
int Stepper_IsVelocityMode(Stepper_t *stepper);

#endif /* __STEPPER_H */
