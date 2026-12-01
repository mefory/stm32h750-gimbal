/**
 * @file    imu_adapter.h
 * @brief   IMU传感器统一接口模块
 * @details 提供统一的IMU数据访问接口，支持多种传感器模式：
 *          - ICM42688单独: 6轴传感器，使用互补滤波
 *          - JY901S单独: 9轴融合传感器，内置Kalman滤波
 *          - 双传感器融合: 同时使用两个传感器，加权融合提高稳定性
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __IMU_ADAPTER_H
#define __IMU_ADAPTER_H

#include "main.h"

/**
 * @brief 传感器模式枚举
 */
typedef enum {
  IMU_MODE_NONE = 0,      ///< 未配置
  IMU_MODE_ICM42688_ONLY, ///< 仅ICM42688（互补滤波）
  IMU_MODE_JY901S_ONLY,   ///< 仅JY901S（内置Kalman）
  IMU_MODE_FUSION,        ///< 双传感器融合
} IMU_Mode_t;

// 兼容旧类型定义
typedef IMU_Mode_t IMU_Type_t;
#define IMU_TYPE_NONE IMU_MODE_NONE
#define IMU_TYPE_ICM42688 IMU_MODE_ICM42688_ONLY
#define IMU_TYPE_JY901S IMU_MODE_JY901S_ONLY

/**
 * @brief IMU配置结构体
 */
typedef struct {
  IMU_Mode_t sensor_mode; ///< 当前传感器模式

  // 滤波器参数
  float complementary_alpha; ///< 互补滤波系数（默认0.98）
  float fusion_alpha;        ///< 双传感器融合系数（JY901S权重，默认0.7）

  // 传感器可用状态
  uint8_t icm42688_available; ///< ICM42688是否可用
  uint8_t jy901s_available;   ///< JY901S是否可用

  // 校准标志
  uint8_t gyro_calibrated; ///< 陀螺仪是否已校准
  uint8_t mag_calibrated;  ///< 磁力计是否已校准

  // 传感器状态
  uint8_t sensor_ready;    ///< 传感器数据就绪标志
  uint32_t last_update_ms; ///< 上次更新时间戳
} IMU_Config_t;

// 兼容旧字段名
#define sensor_type sensor_mode
#define mag_fusion_gain fusion_alpha

/**
 * @brief IMU数据结构（通用）
 */
typedef struct {
  // 姿态角（度）
  float Pitch; ///< 俯仰角 (-90 ~ +90)
  float Roll;  ///< 横滚角 (-180 ~ +180)
  float Yaw;   ///< 航向角 (0 ~ 360)

  // 角速度（度/秒）
  float GyroX; ///< X轴角速度
  float GyroY; ///< Y轴角速度
  float GyroZ; ///< Z轴角速度

  // 加速度（g）
  float AccX; ///< X轴加速度
  float AccY; ///< Y轴加速度
  float AccZ; ///< Z轴加速度

  // 磁场（可选，uT）
  float MagX; ///< X轴磁场强度
  float MagY; ///< Y轴磁场强度
  float MagZ; ///< Z轴磁场强度

  // 温度（可选，°C）
  float Temperature;

  // 状态标志
  uint8_t DataValid;   ///< 数据有效标志
  uint8_t InitSuccess; ///< 初始化成功标志
} IMU_Data_t;

/* ==================== 全局变量 ==================== */

extern IMU_Data_t g_ImuData;     ///< IMU数据全局实例
extern IMU_Config_t g_ImuConfig; ///< IMU配置全局实例

/* ==================== 初始化与控制 ==================== */

/**
 * @brief  初始化IMU系统
 * @retval 0=成功, -1=失败
 * @note   根据main.h中的CURRENT_SENSOR宏选择传感器
 */
int IMU_Init(void);

/**
 * @brief  设置传感器模式
 * @param  mode: 传感器模式
 * @retval 0=成功, -1=不支持
 */
int IMU_SetSensorMode(IMU_Mode_t mode);

/**
 * @brief  获取当前传感器模式
 * @return 传感器模式
 */
IMU_Mode_t IMU_GetSensorMode(void);

/**
 * @brief  设置融合系数
 * @param  alpha: JY901S权重 (0~1, 默认0.7)
 * @note   仅在融合模式下有效
 */
void IMU_SetFusionAlpha(float alpha);

// 兼容旧API
#define IMU_SetSensorType(type) IMU_SetSensorMode(type)
#define IMU_GetSensorType() IMU_GetSensorMode()

/**
 * @brief  配置滤波器参数
 * @param  comp_alpha: 互补滤波系数 (0~1, 默认0.98)
 * @param  mag_gain: 磁力计融合增益 (0~1, 默认0.02)
 */
void IMU_SetFilterParams(float comp_alpha, float mag_gain);

/* ==================== 数据更新 ==================== */

/**
 * @brief  更新IMU数据
 * @param  dt: 时间间隔（秒）
 * @note   需定期调用，建议200Hz
 */
void IMU_Update(float dt);

/**
 * @brief  检查是否有新数据
 * @retval 1=有新数据, 0=无新数据
 */
uint8_t IMU_HasNewData(void);

/* ==================== 校准功能 ==================== */

/**
 * @brief  校准陀螺仪零偏
 * @param  duration_ms: 采样时间（毫秒），建议2000ms
 * @note   校准期间需保持传感器静止
 */
void IMU_CalibrateGyro(uint32_t duration_ms);

/**
 * @brief  校准磁力计
 * @param  duration_ms: 采样时间（毫秒），建议10000ms
 * @note   校准期间需传感器做360°旋转
 */
void IMU_CalibrateMagnetometer(uint32_t duration_ms);

/**
 * @brief  保存校准数据到Flash（预留接口）
 */
void IMU_SaveCalibration(void);

/**
 * @brief  加载校准数据从Flash（预留接口）
 */
void IMU_LoadCalibration(void);

/* ==================== 数据查询 ==================== */

/**
 * @brief  获取姿态角
 * @param  pitch: 俯仰角指针（可为NULL）
 * @param  roll:  横滚角指针（可为NULL）
 * @param  yaw:   航向角指针（可为NULL）
 */
void IMU_GetAngles(float *pitch, float *roll, float *yaw);

/**
 * @brief  获取原始传感器数据
 * @param  gyro:  陀螺仪数据数组 [3]
 * @param  accel: 加速度计数据数组 [3]
 * @param  mag:   磁力计数据数组 [3]，可为NULL
 */
void IMU_GetRawData(float gyro[3], float accel[3], float mag[3]);

/**
 * @brief  获取传感器状态字符串
 * @param  buf: 输出缓冲区
 * @param  size: 缓冲区大小
 */
void IMU_GetStatusString(char *buf, uint16_t size);

#endif // __IMU_ADAPTER_H
