/**
 * @file    pid.h
 * @brief   PID控制器模块
 * @details 标准PID控制算法实现
 *          - 比例、积分、微分三项
 *          - 输出限幅
 *          - 死区设置
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __PID_H
#define __PID_H

#include "main.h"

/**
 * @brief PID控制器结构体
 */
typedef struct {
    // PID增益
    float Kp;      ///< 比例系数
    float Ki;      ///< 积分系数
    float Kd;      ///< 微分系数

    // 内部状态
    float SetPoint;    ///< 目标设定值
    float Integral;    ///< 积分累积值
    float PrevError;   ///< 上次误差值

    // 输出限制
    float OutputMin;   ///< 输出下限
    float OutputMax;   ///< 输出上限

    // 其他配置
    float DeadZone;    ///< 死区阈值（小于此值的误差将被忽略）
} PID_Controller_t;

/**
 * @brief  初始化PID控制器
 * @param  pid: PID结构体指针
 * @param  kp: 比例系数
 * @param  ki: 积分系数
 * @param  kd: 微分系数
 * @param  min: 输出下限
 * @param  max: 输出上限
 */
void PID_Init(PID_Controller_t* pid, float kp, float ki, float kd, float min, float max);

/**
 * @brief  重置PID内部状态
 * @param  pid: PID结构体指针
 * @note   清除积分累积和上次误差，用于控制模式切换时
 */
void PID_Reset(PID_Controller_t* pid);

/**
 * @brief  计算PID输出
 * @param  pid: PID结构体指针
 * @param  measurement: 当前测量值（反馈）
 * @return 控制输出量
 * @note   输出 = Kp×e + Ki×∫e + Kd×Δe/Δt
 */
float PID_Compute(PID_Controller_t* pid, float measurement);

#endif /* __PID_H */
