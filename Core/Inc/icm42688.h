/**
 * @file    icm42688.h
 * @brief   ICM42688 6轴IMU传感器驱动
 * @details TDK/InvenSense ICM42688-P 6轴运动传感器
 *          - 3轴陀螺仪: ±16/8/4/2/500/250/125/62.5 dps
 *          - 3轴加速度计: ±16/8/4/2g
 *          - 片上低通滤波器
 *          - I2C/SPI接口
 * @author  STM32H750 Gimbal Project
 * @date    2025
 */

#ifndef __ICM42688_H
#define __ICM42688_H

#include "main.h"

/* ==================== 寄存器定义 ==================== */

#define ICM42688_ADDRESS          0xD0    // AD0 = 0, 7位地址0x68

// Bank 0 寄存器
#define ICM42688_DEVICE_CONFIG    0x11    // 设备配置
#define ICM42688_DRIVE_CONFIG     0x13    // 驱动配置
#define ICM42688_INT_CONFIG       0x14    // 中断配置
#define ICM42688_FIFO_CONFIG      0x16    // FIFO配置
#define ICM42688_TEMP_DATA1       0x1D    // 温度数据高字节
#define ICM42688_TEMP_DATA0       0x1E    // 温度数据低字节
#define ICM42688_ACCEL_DATA_X1    0x1F    // 加速度X数据高字节
#define ICM42688_GYRO_DATA_X1     0x25    // 陀螺X数据高字节
#define ICM42688_MGMT_CTRL0       0x4B    // 管理控制0
#define ICM42688_INT_STATUS       0x4D    // 中断状态
#define ICM42688_FIFO_COUNTH      0x4E    // FIFO计数高字节
#define ICM42688_FIFO_COUNTL      0x4F    // FIFO计数低字节
#define ICM42688_FIFO_DATA        0x50    // FIFO数据
#define ICM42688_APEX_DATA0       0x51    // APEX数据0
#define ICM42688_APEX_DATA1       0x52    // APEX数据1
#define ICM42688_APEX_DATA2       0x53    // APEX数据2
#define ICM42688_APEX_DATA3       0x54    // APEX数据3
#define ICM42688_APEX_DATA4       0x55    // APEX数据4
#define ICM42688_APEX_DATA5       0x56    // APEX数据5
#define ICM42688_INT_STATUS2      0x57    // 中断状态2
#define ICM42688_INT_STATUS3      0x58    // 中断状态3
#define ICM42688_SIGNAL_PATH_RESET 0x4B   // 信号路径复位
#define ICM42688_INTF_CONFIG0     0x4C    // 接口配置0
#define ICM42688_PWR_MGMT0        0x4E    // 电源管理0
#define ICM42688_GYRO_CONFIG0     0x4F    // 陀螺配置0
#define ICM42688_ACCEL_CONFIG0    0x50    // 加速度配置0
#define ICM42688_GYRO_CONFIG1     0x51    // 陀螺配置1
#define ICM42688_GYRO_ACCEL_CONFIG0 0x52  // 陀螺加速度配置0
#define ICM42688_ACCEL_CONFIG1    0x53    // 加速度配置1
#define ICM42688_TMST_FSYNCH      0x54    // 时间戳帧同步高字节
#define ICM42688_TMST_FSYNCL      0x55    // 时间戳帧同步低字节
#define ICM42688_TMST_FSYNCH_D    0x56    // 时间戳帧同步高字节（延迟）
#define ICM42688_INT_CONFIG0      0x63    // 中断配置0
#define ICM42688_INT_CONFIG1      0x64    // 中断配置1
#define ICM42688_INT_SOURCE0      0x65    // 中断源0
#define ICM42688_INT_SOURCE1      0x66    // 中断源1
#define ICM42688_INT_SOURCE3      0x68    // 中断源3
#define ICM42688_INT_SOURCE4      0x69    // 中断源4
#define ICM42688_FIFO_LOST_PKT0   0x6C    // FIFO丢失包0
#define ICM42688_FIFO_LOST_PKT1   0x6D    // FIFO丢失包1
#define ICM42688_SELF_TEST_CONFIG 0x70    // 自测试配置
#define ICM42688_WHO_AM_I         0x75    // 设备ID
#define ICM42688_REG_BANK_SEL     0x76    // 寄存器组选择

// APEX相关
#define ICM42688_APEX_CONFIG0     0x56    // APEX配置0
#define ICM42688_SMD_CONFIG       0x70    // SMD配置
#define ICM42688_FIFO_CONFIG1     0x5F    // FIFO配置1
#define ICM42688_FIFO_CONFIG2     0x60    // FIFO配置2
#define ICM42688_FIFO_CONFIG3     0x61    // FIFO配置3
#define ICM42688_FSYNC_CONFIG     0x62    // FSYNC配置
#define ICM42688_INT_CONFIG0      0x63    // 中断配置0
#define ICM42688_INT_CONFIG1      0x64    // 中断配置1
#define ICM42688_LP_CONFIG        0x5E    // 低功耗配置

// Bank 1 寄存器
#define ICM42688_SENSOR_CONFIG0   0x03    // 传感器配置0
#define ICM42688_GYRO_CONFIG_STATIC2 0x0B // 陀螺静态配置2
#define ICM42688_GYRO_CONFIG_STATIC3 0x0C // 陀螺静态配置3
#define ICM42688_XG_ST_DATA       0x0F    // X轴自测试数据
#define ICM42688_YG_ST_DATA       0x10    // Y轴自测试数据
#define ICM42688_ZG_ST_DATA       0x11    // Z轴自测试数据
#define ICM42688_TMST_CONFIG0     0x1D    // 时间戳配置0
#define ICM42688_ACCEL_CONFIG_STATIC2 0x26 // 加速度静态配置2
#define ICM42688_ACCEL_CONFIG_STATIC3 0x27 // 加速度静态配置3
#define ICM42688_XA_ST_DATA       0x2E    // X轴加速度自测试数据
#define ICM42688_YA_ST_DATA       0x2F    // Y轴加速度自测试数据
#define ICM42688_ZA_ST_DATA       0x30    // Z轴加速度自测试数据

// Bank 2 寄存器
#define ICM42688_APEX_CONFIG1     0x04    // APEX配置1
#define ICM42688_APEX_CONFIG2     0x05    // APEX配置2
#define ICM42688_APEX_CONFIG3     0x06    // APEX配置3
#define ICM42688_APEX_CONFIG4     0x07    // APEX配置4
#define ICM42688_APEX_CONFIG5     0x08    // APEX配置5
#define ICM42688_APEX_CONFIG6     0x09    // APEX配置6
#define ICM42688_APEX_CONFIG7     0x0A    // APEX配置7
#define ICM42688_APEX_CONFIG8     0x0B    // APEX配置8
#define ICM42688_APEX_CONFIG9     0x0C    // APEX配置9
#define ICM42688_APEX_CONFIG10    0x0D    // APEX配置10
#define ICM42688_INT_SOURCE6      0x0E    // 中断源6
#define ICM42688_INT_SOURCE7      0x0F    // 中断源7
#define ICM42688_APEX_CONFIG11    0x10    // APEX配置11
#define ICM42688_APEX_CONFIG12    0x11    // APEX配置12
#define ICM42688_APEX_CONFIG13    0x12    // APEX配置13
#define ICM42688_APEX_CONFIG14    0x13    // APEX配置14
#define ICM42688_APEX_CONFIG15    0x14    // APEX配置15
#define ICM42688_APEX_CONFIG16    0x15    // APEX配置16
#define ICM42688_APEX_CONFIG17    0x16    // APEX配置17
#define ICM42688_APEX_CONFIG18    0x17    // APEX配置18
#define ICM42688_APEX_CONFIG19    0x18    // APEX配置19
#define ICM42688_XG_OFFSET_USER   0x1F    // X轴陀螺用户偏移
#define ICM42688_YG_OFFSET_USER   0x20    // Y轴陀螺用户偏移
#define ICM42688_ZG_OFFSET_USER   0x21    // Z轴陀螺用户偏移
#define ICM42688_ODR_ALIGN_EN     0x22    // ODR对齐使能

/* ==================== 常量定义 ==================== */

#define ICM42688_WHO_AM_I_VAL     0x47    // 设备ID

// 陀螺量程 (LSB/dps)
#define ICM42688_GYRO_FS_16       16.4f   // ±2000 dps
#define ICM42688_GYRO_FS_8        32.8f   // ±1000 dps
#define ICM42688_GYRO_FS_4        65.5f   // ±500 dps
#define ICM42688_GYRO_FS_2        131.0f  // ±250 dps

// 加速度量程 (LSB/g)
#define ICM42688_ACCEL_FS_16      2048.0f // ±16g
#define ICM42688_ACCEL_FS_8       4096.0f // ±8g
#define ICM42688_ACCEL_FS_4       8192.0f // ±4g
#define ICM42688_ACCEL_FS_2       16384.0f// ±2g

/* ==================== 数据结构 ==================== */

/**
 * @brief ICM42688数据结构
 */
typedef struct {
    // 原始ADC值
    int16_t AccX, AccY, AccZ;     ///< 加速度原始值
    int16_t GyroX, GyroY, GyroZ;   ///< 陀螺原始值
    int16_t Temp;                  ///< 温度原始值

    // 物理单位值
    float AccX_g, AccY_g, AccZ_g;  ///< 加速度 (g)
    float GyroX_dps, GyroY_dps, GyroZ_dps; ///< 角速度 (deg/s)

    // 姿态角（度）
    float Pitch;                   ///< 俯仰角
    float Roll;                    ///< 横滚角
    float Yaw;                     ///< 航向角

    // 陀螺零偏
    float GyroX_Bias;              ///< X轴零偏
    float GyroY_Bias;              ///< Y轴零偏
    float GyroZ_Bias;              ///< Z轴零偏
} ICM42688_Data_t;

/* ==================== 全局变量 ==================== */

extern ICM42688_Data_t icm_data;   ///< ICM42688数据实例
extern float MagFusionGain;        ///< 磁力计融合增益

/* ==================== 函数声明 ==================== */

/**
 * @brief  初始化ICM42688
 * @retval 0=成功, -1=失败
 * @note   配置为:
 *         - 陀螺: ±2000dps, 1kHz ODR
 *         - 加速度: ±16g, 1kHz ODR
 *         - 自动校准陀螺零偏
 */
int ICM_Init(void);

/**
 * @brief  校准陀螺仪零偏
 * @note   采样1000次取平均值，校准期间保持传感器静止
 */
void ICM_CalibrateGyro(void);

/**
 * @brief  读取传感器数据
 * @note   读取加速度、陀螺和温度数据，转换为物理单位
 */
void ICM_Read_Data(void);

/**
 * @brief  更新姿态角（互补滤波）
 * @param  dt: 时间间隔（秒）
 * @note   使用互补滤波器融合加速度计和陀螺仪数据
 */
void ICM_Update_Angles(float dt);

/**
 * @brief  融合磁力计航向角
 * @param  mag_heading: 磁力计计算的航向角（度）
 * @note   使用互补滤波器融合陀螺积分航向和磁力计航向
 */
void ICM_FuseMagYaw(float mag_heading);

#endif // __ICM42688_H
