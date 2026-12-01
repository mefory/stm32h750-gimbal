/**
 * @file    dwt_delay.h
 * @brief   DWT计数器延时模块
 * @details 使用Cortex-M7的DWT（Data Watchpoint and Trace）单元
 *          实现高精度的微秒/纳秒级延时和时间戳
 *          - 不依赖SysTick，可用于中断和DMA环境
 *          - 64位时间戳，支持长时间运行
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __DWT_DELAY_H
#define __DWT_DELAY_H

#include "main.h"

/**
 * @brief  初始化DWT计数器
 * @note   必须在使用其他延时函数前调用
 *         使能CYCCNT周期计数器，频率等于系统核心时钟
 */
void DWT_Init(void);

/**
 * @brief  微秒级延时（阻塞）
 * @param  us: 延时微秒数
 * @note   基于DWT周期计数器实现，精度取决于SystemCoreClock配置
 */
void DWT_Delay_us(volatile uint32_t us);

/**
 * @brief  纳秒级延时（阻塞，近似）
 * @param  ns: 延时纳秒数
 * @note   对于400MHz系统，1ns≈0.4周期，最小精度约2.5ns
 */
void DWT_Delay_ns(volatile uint32_t ns);

/**
 * @brief  毫秒级延时（阻塞）
 * @param  ms: 延时毫秒数
 */
void DWT_Delay_ms(volatile uint32_t ms);

/**
 * @brief  获取64位微秒时间戳
 * @return 从DWT_Init()调用开始的微秒数
 * @note   自动处理32位计数器溢出，可连续运行约584万年
 *         内部使用 __disable_irq 临界区，不适合在中断中频繁调用
 */
uint64_t DWT_GetMicros(void);

#endif /* __DWT_DELAY_H */
