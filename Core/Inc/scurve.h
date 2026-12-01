/**
 * @file    scurve.h
 * @brief   S型速度曲线生成模块
 * @details 实现平滑的S型加减速曲线
 *          - 加速段：SmoothStep函数平滑过渡
 *          - 匀速段：保持最高速度
 *          - 减速段：平滑减速到停止
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __SCURVE_H
#define __SCURVE_H

#include "main.h"

/**
 * @brief  计算S型速度曲线的脉冲延时
 * @param  step_index: 当前步索引（0 ~ total_steps-1）
 * @param  total_steps: 总步数
 * @param  start_delay_us: 起始延时（微秒）= 起止速度
 * @param  target_delay_us: 目标延时（微秒）= 最高速度
 * @param  accel_steps: 加速段步数
 * @return 当前步的脉冲延时（微秒）
 * @note   速度在频率域线性插值，然后转换为延时
 *         短距离时自动转换为三角形曲线（无匀速段）
 */
uint32_t SCurve_CalculateDelay(uint32_t step_index, uint32_t total_steps,
                                uint32_t start_delay_us, uint32_t target_delay_us,
                                uint32_t accel_steps);

/**
 * @brief  计算S型速度曲线的脉冲延时（ISR 优化版本）
 * @param  step_index: 当前步索引（0 ~ total_steps-1）
 * @param  total_steps: 总步数
 * @param  accel_steps: 加速段步数（已做三角形曲线自适应）
 * @param  freq_start: 起始频率 (Hz) = 1e6 / start_delay_us（调用方预算）
 * @param  freq_target: 目标频率 (Hz) = 1e6 / target_delay_us（调用方预算）
 * @return 当前步的脉冲延时（微秒）
 * @note   与 SCurve_CalculateDelay 算法等价，但省去 ISR 内 2 次浮点除法
 *         调用方（主循环）预算 freq_start/freq_target 后传入
 *         仅保留 1 次除法（频率转延时），适合在逐步定时器事件 ISR 中调用
 */
uint32_t SCurve_CalculateDelay_Fast(uint32_t step_index, uint32_t total_steps,
                                     uint32_t accel_steps, float freq_start,
                                     float freq_target);

#endif /* __SCURVE_H */
