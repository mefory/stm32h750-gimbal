/**
 * @file    icm42688.c
 * @brief   ICM42688 6轴IMU传感器驱动实现
 * @details 实现ICM42688-P的I2C通信、数据读取和姿态解算
 *          - 软件I2C通信（PB6/PB7）
 *          - 互补滤波姿态解算
 *          - 陀螺零偏校准
 *          - 磁力计航向融合
 */

#include "icm42688.h"
#include "soft_i2c.h"
#include "dwt_delay.h"
#include <math.h>

/* ==================== 全局变量 ==================== */

ICM42688_Data_t icm_data = {0};
float MagFusionGain = 0.02f;  ///< 磁力计融合增益，默认2%

/* ==================== 内部常量 ==================== */

#define ICM_GYRO_SENSITIVITY   16.4f    ///< 陀螺灵敏度 (LSB/dps) @ ±2000dps
#define ICM_ACCEL_SENSITIVITY  2048.0f  ///< 加速度灵敏度 (LSB/g) @ ±16g
#define CALIB_SAMPLES          1000     ///< 校准采样次数
#define DEFAULT_ALPHA          0.98f    ///< 默认互补滤波系数

/* ==================== 内部函数 ==================== */

/**
 * @brief  写寄存器
 */
static void ICM_WriteReg(uint8_t reg, uint8_t val)
{
    IIC_Write_One_Byte(ICM42688_ADDRESS, reg, val);
}

/**
 * @brief  读寄存器
 */
static uint8_t ICM_ReadReg(uint8_t reg)
{
    return IIC_Read_One_Byte(ICM42688_ADDRESS, reg);
}

/**
 * @brief  读多字节寄存器
 */
static void ICM_ReadRegs(uint8_t reg, uint8_t* buf, uint8_t len)
{
    IIC_Read_Bytes(ICM42688_ADDRESS, reg, len, buf);
}

/**
 * @brief  选择寄存器组
 */
static void ICM_SelectBank(uint8_t bank)
{
    ICM_WriteReg(ICM42688_REG_BANK_SEL, bank);
    DWT_Delay_us(20);
}

/* ==================== 校准功能 ==================== */

/**
 * @brief  校准陀螺仪零偏
 * @note   采样1000次取平均值，校准期间需保持传感器静止
 */
void ICM_CalibrateGyro(void)
{
    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;
    uint8_t buf[6];

    // 采样1000次
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        ICM_ReadRegs(ICM42688_GYRO_DATA_X1, buf, 6);

        int16_t gx = (int16_t)((buf[0] << 8) | buf[1]);
        int16_t gy = (int16_t)((buf[2] << 8) | buf[3]);
        int16_t gz = (int16_t)((buf[4] << 8) | buf[5]);

        gyro_x_sum += gx;
        gyro_y_sum += gy;
        gyro_z_sum += gz;

        DWT_Delay_ms(1);
    }

    // 计算零偏（转换为度/秒）
    icm_data.GyroX_Bias = (float)gyro_x_sum / (float)CALIB_SAMPLES / ICM_GYRO_SENSITIVITY;
    icm_data.GyroY_Bias = (float)gyro_y_sum / (float)CALIB_SAMPLES / ICM_GYRO_SENSITIVITY;
    icm_data.GyroZ_Bias = (float)gyro_z_sum / (float)CALIB_SAMPLES / ICM_GYRO_SENSITIVITY;
}

/* ==================== 初始化 ==================== */

/**
 * @brief  初始化ICM42688
 * @retval 0=成功, -1=失败
 */
int ICM_Init(void)
{
    uint8_t whoami;

    // 初始化I2C
    IIC_Init();
    DWT_Delay_ms(100);

    // 选择Bank 0
    ICM_SelectBank(0);

    // 检查设备ID
    whoami = ICM_ReadReg(ICM42688_WHO_AM_I);
    if (whoami != ICM42688_WHO_AM_I_VAL) {
        return -1;  // 设备ID不匹配
    }

    // 软复位
    ICM_WriteReg(ICM42688_DEVICE_CONFIG, 0x01);
    DWT_Delay_ms(100);

    // 配置电源管理：使能陀螺和加速度计（低噪声模式）
    // GYRO_MODE=11 (低噪声), ACCEL_MODE=11 (低噪声)
    ICM_WriteReg(ICM42688_PWR_MGMT0, 0x0F);
    DWT_Delay_ms(1);

    // 配置陀螺：±2000dps, 1kHz ODR
    // GYRO_FS_SEL=00 (±2000dps), GYRO_ODR=0110 (1kHz)
    ICM_WriteReg(ICM42688_GYRO_CONFIG0, 0x06);

    // 配置加速度：±16g, 1kHz ODR
    // ACCEL_FS_SEL=00 (±16g), ACCEL_ODR=0110 (1kHz)
    ICM_WriteReg(ICM42688_ACCEL_CONFIG0, 0x06);

    DWT_Delay_ms(50);

    // 陀螺零偏校准
    ICM_CalibrateGyro();

    return 0;
}

/* ==================== 数据读取 ==================== */

/**
 * @brief  读取传感器数据
 * @note   读取加速度、陀螺和温度数据，转换为物理单位
 */
void ICM_Read_Data(void)
{
    uint8_t buf[14];

    // 从0x1F开始读取14字节：温度(2) + 加速度(6) + 陀螺(6)
    ICM_ReadRegs(ICM42688_ACCEL_DATA_X1, buf, 14);

    // 解析加速度
    icm_data.AccX = (int16_t)((buf[0] << 8) | buf[1]);
    icm_data.AccY = (int16_t)((buf[2] << 8) | buf[3]);
    icm_data.AccZ = (int16_t)((buf[4] << 8) | buf[5]);

    // 解析陀螺
    icm_data.GyroX = (int16_t)((buf[6] << 8) | buf[7]);
    icm_data.GyroY = (int16_t)((buf[8] << 8) | buf[9]);
    icm_data.GyroZ = (int16_t)((buf[10] << 8) | buf[11]);

    // 解析温度
    icm_data.Temp = (int16_t)((buf[12] << 8) | buf[13]);

    // 转换为物理单位
    icm_data.AccX_g = (float)icm_data.AccX / ICM_ACCEL_SENSITIVITY;
    icm_data.AccY_g = (float)icm_data.AccY / ICM_ACCEL_SENSITIVITY;
    icm_data.AccZ_g = (float)icm_data.AccZ / ICM_ACCEL_SENSITIVITY;

    icm_data.GyroX_dps = (float)icm_data.GyroX / ICM_GYRO_SENSITIVITY - icm_data.GyroX_Bias;
    icm_data.GyroY_dps = (float)icm_data.GyroY / ICM_GYRO_SENSITIVITY - icm_data.GyroY_Bias;
    icm_data.GyroZ_dps = (float)icm_data.GyroZ / ICM_GYRO_SENSITIVITY - icm_data.GyroZ_Bias;
}

/* ==================== 姿态解算 ==================== */

/**
 * @brief  更新姿态角（互补滤波）
 * @param  dt: 时间间隔（秒）
 * @note   使用互补滤波器融合加速度计和陀螺仪数据
 *         适用于大多数应用场景，响应快且稳定
 */
void ICM_Update_Angles(float dt)
{
    // 1. 从加速度计算姿态角（假设传感器静止或匀速运动）
    //    俯仰角: atan2(AccY, AccZ)
    //    横滚角: atan2(-AccX, sqrt(AccY² + AccZ²))
    float accel_pitch = atan2f(icm_data.AccY_g, icm_data.AccZ_g) * 57.29578f;
    float accel_roll = atan2f(-icm_data.AccX_g,
                              sqrtf(icm_data.AccY_g * icm_data.AccY_g +
                                    icm_data.AccZ_g * icm_data.AccZ_g)) * 57.29578f;

    // 2. 互补滤波融合陀螺和加速度计
    //    angle = α × (angle_prev + gyro × dt) + (1 - α) × accel_angle
    //    默认α=0.98，即98%信任陀螺，2%信任加速度计
    icm_data.Pitch = DEFAULT_ALPHA * (icm_data.Pitch + icm_data.GyroX_dps * dt) +
                     (1.0f - DEFAULT_ALPHA) * accel_pitch;
    icm_data.Roll = DEFAULT_ALPHA * (icm_data.Roll + icm_data.GyroY_dps * dt) +
                    (1.0f - DEFAULT_ALPHA) * accel_roll;

    // 3. 航向角纯陀螺积分（会漂移，需要磁力计校正）
    icm_data.Yaw += icm_data.GyroZ_dps * dt;
}

/**
 * @brief  融合磁力计航向角
 * @param  mag_heading: 磁力计计算的航向角（度）
 * @note   使用互补滤波器融合陀螺积分航向和磁力计航向
 *         磁力计提供绝对参考，消除陀螺漂移
 */
void ICM_FuseMagYaw(float mag_heading)
{
    // 1. 计算角度差（考虑角度回绕）
    float error = mag_heading - icm_data.Yaw;

    // 归一化误差到 -180° ~ +180°
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;

    // 2. 互补滤波融合
    //    新航向 = 旧航向 + 增益 × 误差
    //    增益通常很小(0.01~0.05)，因为磁力计有噪声
    icm_data.Yaw += error * MagFusionGain;

    // 3. 归一化航向到 0° ~ 360°
    while (icm_data.Yaw < 0.0f) icm_data.Yaw += 360.0f;
    while (icm_data.Yaw >= 360.0f) icm_data.Yaw -= 360.0f;
}
