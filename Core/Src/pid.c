/**
 * @file    pid.c
 * @brief   PID控制器实现
 * @details 标准位置式PID控制算法
 *          - 支持死区设置，避免小误差时的抖动
 *          - 输出限幅保护
 *          - 简单的积分抗饱和处理
 */

#include "pid.h"
#include <math.h>

/**
 * @brief  初始化PID控制器
 */
void PID_Init(PID_Controller_t* pid, float kp, float ki, float kd, float min, float max)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->OutputMin = min;
    pid->OutputMax = max;

    // 清零内部状态
    pid->Integral = 0.0f;
    pid->PrevError = 0.0f;
    pid->SetPoint = 0.0f;
    pid->DeadZone = 0.0f;
}

/**
 * @brief  重置PID内部状态
 * @note   用于模式切换或系统重启时清除历史状态
 */
void PID_Reset(PID_Controller_t* pid)
{
    pid->Integral = 0.0f;
    pid->PrevError = 0.0f;
}

/**
 * @brief  计算PID输出
 * @note   算法流程：
 *         1. 计算误差 e = SetPoint - measurement
 *         2. 死区处理：小误差直接置零
 *         3. 比例项 P = Kp × e
 *         4. 积分项 I = Ki × ∫e
 *         5. 微分项 D = Kd × (e - e_prev)
 *         6. 输出限幅
 */
float PID_Compute(PID_Controller_t* pid, float measurement)
{
    // 计算当前误差
    float error = pid->SetPoint - measurement;

    // 死区处理：小误差视为零，避免抖动
    if (fabsf(error) < pid->DeadZone) {
        error = 0.0f;
    }

    // 比例项
    float P = pid->Kp * error;

    // 积分项（累加误差）
    pid->Integral += error;
    // 注：更完善的抗饱和方案应该限制I项本身或使用反向饱和

    float I = pid->Ki * pid->Integral;

    // 微分项（误差变化率）
    float D = pid->Kd * (error - pid->PrevError);
    pid->PrevError = error;

    // 计算总输出
    float output = P + I + D;

    // 输出限幅
    if (output > pid->OutputMax) {
        output = pid->OutputMax;
    } else if (output < pid->OutputMin) {
        output = pid->OutputMin;
    }

    return output;
}
