/**
 * @file    scurve.c
 * @brief   S型速度曲线实现
 * @details 使用SmoothStep函数(3x²-2x³)生成平滑的S型曲线
 *          在速度域进行线性插值，确保运动平滑
 */

#include "scurve.h"
#include <math.h>

/**
 * @brief  SmoothStep平滑函数（Hermite插值）
 * @param  t: 归一化进度（0.0 ~ 1.0）
 * @return 平滑后的值（0.0 ~ 1.0）
 * @note   公式: f(t) = 3t² - 2t³
 *         在t=0和t=1处导数为0，实现平滑过渡
 */
static float SmoothStep(float t)
{
    if (t < 0.0f) return 0.0f;
    if (t > 1.0f) return 1.0f;
    return t * t * (3.0f - 2.0f * t);
}

/**
 * @brief  计算S型速度曲线的脉冲延时
 * @note   速度曲线分为三段：
 *         1. 加速段：使用SmoothStep平滑加速
 *         2. 匀速段：保持最高速度
 *         3. 减速段：使用SmoothStep平滑减速
 */
uint32_t SCurve_CalculateDelay(uint32_t step_index, uint32_t total_steps,
                                uint32_t start_delay_us, uint32_t target_delay_us,
                                uint32_t accel_steps)
{
    // 参数保护
    if (total_steps == 0) return start_delay_us;

    // 短距离时转换为三角形曲线（无匀速段）
    if (accel_steps * 2 > total_steps) {
        accel_steps = total_steps / 2;
    }

    float progress = 0.0f;
    uint8_t is_constant = 0;

    // 判断当前处于哪个运动阶段
    if (step_index < accel_steps) {
        // 加速段
        progress = (float)step_index / (float)accel_steps;
    } else if (step_index >= (total_steps - accel_steps)) {
        // 减速段
        uint32_t decel_index = step_index - (total_steps - accel_steps);
        progress = 1.0f - ((float)decel_index / (float)accel_steps);
    } else {
        // 匀速段
        is_constant = 1;
        progress = 1.0f;
    }

    // 匀速段直接返回最高速度对应的延时
    if (is_constant) {
        return target_delay_us;
    }

    // 使用SmoothStep计算速度因子
    float speed_factor = SmoothStep(progress);

    // 在频率域进行线性插值（更符合物理特性）
    // f_start = 1000000 / start_delay  (Hz)
    // f_target = 1000000 / target_delay (Hz)
    // f_current = f_start + (f_target - f_start) × speed_factor
    float freq_start = 1000000.0f / start_delay_us;
    float freq_target = 1000000.0f / target_delay_us;
    float freq_current = freq_start + (freq_target - freq_start) * speed_factor;

    // 防止除零
    if (freq_current < 1.0f) freq_current = 1.0f;

    // 频率转延时
    return (uint32_t)(1000000.0f / freq_current);
}

/**
 * @brief  计算S型速度曲线的脉冲延时（ISR 优化版本）
 * @note   算法与 SCurve_CalculateDelay 等价,但接收预算好的频率值
 *         消除 ISR 内 2 次浮点除法（1e6/start_delay、1e6/target_delay）
 *         仅保留 1 次除法（频率转延时）和 SmoothStep 的乘法运算
 *         适合在 TIM3/TIM4 逐步更新事件 ISR 中调用
 */
uint32_t SCurve_CalculateDelay_Fast(uint32_t step_index, uint32_t total_steps,
                                     uint32_t accel_steps, float freq_start,
                                     float freq_target)
{
    // 参数保护
    if (total_steps == 0) return (uint32_t)(1000000.0f / freq_start);

    // 短距离时转换为三角形曲线（无匀速段）
    if (accel_steps * 2 > total_steps) {
        accel_steps = total_steps / 2;
        if (accel_steps == 0) accel_steps = 1; // 防止下方除零
    }

    float progress = 0.0f;
    uint8_t is_constant = 0;

    // 判断当前处于哪个运动阶段
    if (step_index < accel_steps) {
        // 加速段
        progress = (float)step_index / (float)accel_steps;
    } else if (step_index >= (total_steps - accel_steps)) {
        // 减速段
        uint32_t decel_index = step_index - (total_steps - accel_steps);
        progress = 1.0f - ((float)decel_index / (float)accel_steps);
    } else {
        // 匀速段
        is_constant = 1;
        progress = 1.0f;
    }

    // 匀速段直接返回最高速度对应的延时
    if (is_constant) {
        return (uint32_t)(1000000.0f / freq_target);
    }

    // 使用SmoothStep计算速度因子
    float speed_factor = progress * progress * (3.0f - 2.0f * progress);

    // 频率域线性插值（使用预算好的频率值，省去 2 次除法）
    float freq_current = freq_start + (freq_target - freq_start) * speed_factor;

    // 防止除零
    if (freq_current < 1.0f) freq_current = 1.0f;

    // 频率转延时
    return (uint32_t)(1000000.0f / freq_current);
}
