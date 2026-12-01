/**
 * @file    jy901s.h
 * @brief   JY901S 9轴IMU传感器驱动
 * @details WitMotion JY901S陀螺仪姿态传感器
 *          - 内置Kalman滤波，数据已融合
 *          - 输出: 加速度、陀螺、磁场、姿态角
 *          - I2C接口通信
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __JY901S_H
#define __JY901S_H

#include "main.h"

/* ==================== 寄存器地址 ==================== */

// 数据寄存器起始地址（连续读取）
#define JY901S_REG_AX       0x34    ///< 加速度X低字节
#define JY901S_REG_AY       0x35    ///< 加速度X高字节
#define JY901S_REG_AZ       0x36    ///< 加速度Y低字节
#define JY901S_REG_GX       0x37    ///< 加速度Y高字节
#define JY901S_REG_GY       0x38    ///< 加速度Z低字节
#define JY901S_REG_GZ       0x39    ///< 加速度Z高字节
#define JY901S_REG_HX       0x3A    ///< 陀螺X低字节
#define JY901S_REG_HY       0x3B    ///< 陀螺X高字节
#define JY901S_REG_HZ       0x3C    ///< 陀螺Y低字节
#define JY901S_REG_ROLL     0x3D    ///< 陀螺Y高字节
#define JY901S_REG_PITCH    0x3E    ///< 陀螺Z低字节
#define JY901S_REG_YAW      0x3F    ///< 陀螺Z高字节

#define JY901S_I2C_ADDR     0x50    ///< 默认I2C地址

/* ==================== 数据结构 ==================== */

/**
 * @brief JY901S数据结构
 */
typedef struct {
    // 加速度 (g)
    float AccX, AccY, AccZ;

    // 角速度 (度/秒)
    float GyroX, GyroY, GyroZ;

    // 磁场 (原始值, 需校准)
    float MagX, MagY, MagZ;

    // 姿态角 (度)
    float Roll;    ///< 横滚角 (-180 ~ +180)
    float Pitch;   ///< 俯仰角 (-90 ~ +90)
    float Yaw;     ///< 航向角 (0 ~ 360)

    // 温度 (°C)
    float Temperature;
} JY901S_Data_t;

/* ==================== 全局变量 ==================== */

extern JY901S_Data_t jy901s_data;  ///< JY901S数据实例

/* ==================== 函数声明 ==================== */

/**
 * @brief  初始化JY901S
 * @retval 0=成功, -1=失败
 * @note   检测设备是否存在，无需额外配置
 */
int JY901S_Init(void);

/**
 * @brief  读取传感器数据
 * @note   读取加速度、陀螺、磁场和姿态角数据
 */
void JY901S_Read_Data(void);

/**
 * @brief  检查数据是否就绪
 * @retval 1=就绪, 0=未就绪
 */
uint8_t JY901S_DataReady(void);

/**
 * @brief  获取最近一次DMA样本完成时间
 * @return HAL毫秒时间戳，尚未收到有效样本时为0
 */
uint32_t JY901S_GetLastUpdateMs(void);

/**
 * @brief  获取I2C传输错误累计次数
 */
uint32_t JY901S_GetErrorCount(void);

#endif // __JY901S_H
