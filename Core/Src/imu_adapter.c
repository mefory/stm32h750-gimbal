/**
 * @file    imu_adapter.c
 * @brief   IMU传感器统一接口实现
 * @details 提供统一的IMU数据访问接口，屏蔽底层传感器差异
 *          支持 ICM42688、JY901S 及双传感器融合模式
 */

#include "imu_adapter.h"
#include "dwt_delay.h"
#include "icm42688.h" // 始终包含
#include "jy901s.h"   // 始终包含
#include <math.h>
#include <stdio.h>
#include <string.h>


/* ==================== 全局变量 ==================== */

IMU_Data_t g_ImuData = {0};
IMU_Config_t g_ImuConfig = {0};

// 默认配置参数
#define DEFAULT_COMP_ALPHA 0.98f  ///< ICM互补滤波系数
#define DEFAULT_FUSION_ALPHA 0.7f ///< 双传感器融合权重 (JY901S占比)

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief 角度归一化 (0 ~ 360)
 */
static float NormalizeAngle(float angle) {
  while (angle >= 360.0f)
    angle -= 360.0f;
  while (angle < 0.0f)
    angle += 360.0f;
  return angle;
}

/**
 * @brief 计算角度差 (angle1 - angle2)，结果在 -180 ~ 180 之间
 */
static float AngleDiff(float a, float b) {
  float diff = a - b;
  while (diff > 180.0f)
    diff -= 360.0f;
  while (diff < -180.0f)
    diff += 360.0f;
  return diff;
}

/* ==================== 初始化与控制 ==================== */

/**
 * @brief  初始化IMU系统
 */
int IMU_Init(void) {
  int ret = 0;

  // 清零数据结构
  memset(&g_ImuData, 0, sizeof(IMU_Data_t));
  memset(&g_ImuConfig, 0, sizeof(IMU_Config_t));

  // 设置默认参数
  g_ImuConfig.complementary_alpha = DEFAULT_COMP_ALPHA;
  g_ImuConfig.fusion_alpha = DEFAULT_FUSION_ALPHA;

  // 确定初始模式（由 macro 决定）
#if (CURRENT_SENSOR_MODE == SENSOR_MODE_ICM42688_ONLY)
  g_ImuConfig.sensor_mode = IMU_MODE_ICM42688_ONLY;
#elif (CURRENT_SENSOR_MODE == SENSOR_MODE_JY901S_ONLY)
  g_ImuConfig.sensor_mode = IMU_MODE_JY901S_ONLY;
#elif (CURRENT_SENSOR_MODE == SENSOR_MODE_FUSION)
  g_ImuConfig.sensor_mode = IMU_MODE_FUSION;
#else
  g_ImuConfig.sensor_mode = IMU_MODE_NONE;
#endif

  // 初始化 ICM42688 (如果模式需要)
  if (g_ImuConfig.sensor_mode == IMU_MODE_ICM42688_ONLY ||
      g_ImuConfig.sensor_mode == IMU_MODE_FUSION) {
    if (ICM_Init() == 0) {
      g_ImuConfig.icm42688_available = 1;
    } else {
      // 如果是必须的传感器但初始化失败
      if (g_ImuConfig.sensor_mode == IMU_MODE_ICM42688_ONLY)
        ret = -1;
    }
  }

  // 初始化 JY901S (如果模式需要)
  if (g_ImuConfig.sensor_mode == IMU_MODE_JY901S_ONLY ||
      g_ImuConfig.sensor_mode == IMU_MODE_FUSION) {
    if (JY901S_Init() == 0) {
      g_ImuConfig.jy901s_available = 1;
    } else {
      if (g_ImuConfig.sensor_mode == IMU_MODE_JY901S_ONLY)
        ret = -1;
    }
  }

  // 双传感器模式下，至少要有一个可用才算初始化成功
  if (g_ImuConfig.sensor_mode == IMU_MODE_FUSION) {
    if (!g_ImuConfig.icm42688_available && !g_ImuConfig.jy901s_available) {
      ret = -1;
    }
  }

  g_ImuData.InitSuccess = (ret == 0) ? 1 : 0;
  return ret;
}

/**
 * @brief  设置传感器模式（运行时切换，需重新初始化）
 */
int IMU_SetSensorMode(IMU_Mode_t mode) {
  if (mode == IMU_MODE_NONE)
    return -1;

  // 简单设置模式，实际切换可能需要更复杂的资源释放或重新初始化逻辑
  // 这里仅修改配置，下一次循环或调用 Init 生效
  g_ImuConfig.sensor_mode = mode;
  return IMU_Init(); // 立即重新初始化
}

/**
 * @brief  获取当前传感器模式
 */
IMU_Mode_t IMU_GetSensorMode(void) { return g_ImuConfig.sensor_mode; }

/**
 * @brief  配置滤波器参数
 */
void IMU_SetFilterParams(
    float comp_alpha,
    float
        mag_gain) { // 注意：第二个参数名为了兼容旧API保留，实际用于fusion_alpha
  // 限制范围
  if (comp_alpha < 0.0f)
    comp_alpha = 0.0f;
  if (comp_alpha > 1.0f)
    comp_alpha = 1.0f;

  // 在融合模式下，第二个参数作为 fusion_alpha
  float fusion_alpha = mag_gain;
  if (fusion_alpha < 0.0f)
    fusion_alpha = 0.0f;
  if (fusion_alpha > 1.0f)
    fusion_alpha = 1.0f;

  g_ImuConfig.complementary_alpha = comp_alpha;
  g_ImuConfig.fusion_alpha = fusion_alpha;
}

/**
 * @brief  设置融合系数
 */
void IMU_SetFusionAlpha(float alpha) {
  if (alpha < 0.0f)
    alpha = 0.0f;
  if (alpha > 1.0f)
    alpha = 1.0f;
  g_ImuConfig.fusion_alpha = alpha;
}

/* ==================== 数据更新 ==================== */

/**
 * @brief  更新IMU数据
 */
void IMU_Update(float dt) {
  uint8_t has_new_data = 0;

  // 1. 读取 ICM42688 数据
  if (g_ImuConfig.icm42688_available) {
    ICM_Read_Data();
    ICM_Update_Angles(dt); // 互补滤波解算
                           // 注意：无需再融合磁力计，这里只做基础解算
  }

  // 2. 读取 JY901S 数据
  if (g_ImuConfig.jy901s_available) {
    JY901S_Read_Data();
  }

  // 3. 根据模式填充 g_ImuData
  switch (g_ImuConfig.sensor_mode) {
  case IMU_MODE_ICM42688_ONLY:
    if (g_ImuConfig.icm42688_available) {
      g_ImuData.Pitch = icm_data.Pitch;
      g_ImuData.Roll = icm_data.Roll;
      g_ImuData.Yaw = icm_data.Yaw;

      g_ImuData.GyroX = icm_data.GyroX_dps;
      g_ImuData.GyroY = icm_data.GyroY_dps;
      g_ImuData.GyroZ = icm_data.GyroZ_dps;

      g_ImuData.AccX = icm_data.AccX_g;
      g_ImuData.AccY = icm_data.AccY_g;
      g_ImuData.AccZ = icm_data.AccZ_g;

      g_ImuData.Temperature = icm_data.Temp / 333.87f + 21.0f;
      has_new_data = 1;
    }
    break;

  case IMU_MODE_JY901S_ONLY:
    if (g_ImuConfig.jy901s_available) {
      g_ImuData.Pitch = jy901s_data.Pitch;
      g_ImuData.Roll = jy901s_data.Roll;
      g_ImuData.Yaw = jy901s_data.Yaw;

      g_ImuData.GyroX = jy901s_data.GyroX;
      g_ImuData.GyroY = jy901s_data.GyroY;
      g_ImuData.GyroZ = jy901s_data.GyroZ;

      g_ImuData.AccX = jy901s_data.AccX;
      g_ImuData.AccY = jy901s_data.AccY;
      g_ImuData.AccZ = jy901s_data.AccZ;

      g_ImuData.MagX = jy901s_data.MagX;
      g_ImuData.MagY = jy901s_data.MagY;
      g_ImuData.MagZ = jy901s_data.MagZ;

      g_ImuData.Temperature = jy901s_data.Temperature;
      has_new_data = 1;
    }
    break;

  case IMU_MODE_FUSION:
    // 融合模式：
    // 如果两个都可用，加权平均姿态角
    // 如果只有一个可用，退化为单一模式
    if (g_ImuConfig.icm42688_available && g_ImuConfig.jy901s_available) {
      float alpha = g_ImuConfig.fusion_alpha; // JY901S 权重

      // Pitch 融合
      g_ImuData.Pitch =
          alpha * jy901s_data.Pitch + (1.0f - alpha) * icm_data.Pitch;

      // Roll 融合
      g_ImuData.Roll =
          alpha * jy901s_data.Roll + (1.0f - alpha) * icm_data.Roll;

      // Yaw 融合 (处理 0-360 跳变)
      float yaw_diff = AngleDiff(jy901s_data.Yaw, icm_data.Yaw);
      g_ImuData.Yaw = NormalizeAngle(icm_data.Yaw + yaw_diff * alpha);

      // 原始数据优先使用 ICM (通常更新更快，或者是本地直读)
      g_ImuData.GyroX = icm_data.GyroX_dps;
      g_ImuData.GyroY = icm_data.GyroY_dps;
      g_ImuData.GyroZ = icm_data.GyroZ_dps;

      g_ImuData.AccX = icm_data.AccX_g;
      g_ImuData.AccY = icm_data.AccY_g;
      g_ImuData.AccZ = icm_data.AccZ_g;

      // 磁力计只有 JY901S 有
      g_ImuData.MagX = jy901s_data.MagX;
      g_ImuData.MagY = jy901s_data.MagY;
      g_ImuData.MagZ = jy901s_data.MagZ;

      has_new_data = 1;
    } else if (g_ImuConfig.jy901s_available) {
      // 退化为 JY901S
      g_ImuData.Pitch = jy901s_data.Pitch;
      g_ImuData.Roll = jy901s_data.Roll;
      g_ImuData.Yaw = jy901s_data.Yaw;
      has_new_data = 1;
    } else if (g_ImuConfig.icm42688_available) {
      // 退化为 ICM
      g_ImuData.Pitch = icm_data.Pitch;
      g_ImuData.Roll = icm_data.Roll;
      g_ImuData.Yaw = icm_data.Yaw;
      has_new_data = 1;
    }
    break;

  default:
    break;
  }

  g_ImuData.DataValid = has_new_data;
  g_ImuConfig.sensor_ready = has_new_data;
  g_ImuConfig.last_update_ms = HAL_GetTick();
}

/**
 * @brief  检查是否有新数据
 */
uint8_t IMU_HasNewData(void) { return g_ImuConfig.sensor_ready; }

/* ==================== 校准功能 ==================== */

/**
 * @brief  校准陀螺仪零偏
 */
void IMU_CalibrateGyro(uint32_t duration_ms) {
  // 根据可用情况分发校准命令
  if (g_ImuConfig.icm42688_available) {
    ICM_CalibrateGyro();
  }
  // JY901S 内部校准通常通过专用指令，此处暂不触发或视为已完成
  if (g_ImuConfig.jy901s_available) {
    // 预留：发送JY901S校准指令
  }
  g_ImuConfig.gyro_calibrated = 1;
}

/**
 * @brief  校准磁力计
 */
void IMU_CalibrateMagnetometer(uint32_t duration_ms) {
  if (g_ImuConfig.jy901s_available) {
    // 预留：发送JY901S磁力计校准指令
    // JY901S 需发送进入校准模式指令，旋转后再发送退出/保存指令
  }
  g_ImuConfig.mag_calibrated = 1;
}

/**
 * @brief  保存校准数据（预留）
 */
void IMU_SaveCalibration(void) {
  // 预留
}

/**
 * @brief  加载校准数据（预留）
 */
void IMU_LoadCalibration(void) {
  // 预留
}

/* ==================== 数据查询 ==================== */

/**
 * @brief  获取姿态角
 */
void IMU_GetAngles(float *pitch, float *roll, float *yaw) {
  if (pitch)
    *pitch = g_ImuData.Pitch;
  if (roll)
    *roll = g_ImuData.Roll;
  if (yaw)
    *yaw = g_ImuData.Yaw;
}

/**
 * @brief  获取原始传感器数据
 */
void IMU_GetRawData(float gyro[3], float accel[3], float mag[3]) {
  if (gyro) {
    gyro[0] = g_ImuData.GyroX;
    gyro[1] = g_ImuData.GyroY;
    gyro[2] = g_ImuData.GyroZ;
  }
  if (accel) {
    accel[0] = g_ImuData.AccX;
    accel[1] = g_ImuData.AccY;
    accel[2] = g_ImuData.AccZ;
  }
  if (mag) {
    mag[0] = g_ImuData.MagX;
    mag[1] = g_ImuData.MagY;
    mag[2] = g_ImuData.MagZ;
  }
}

/**
 * @brief  获取传感器状态字符串
 */
void IMU_GetStatusString(char *buf, uint16_t size) {
  if (buf == NULL || size == 0)
    return;

  const char *mode_str;
  switch (g_ImuConfig.sensor_mode) {
  case IMU_MODE_ICM42688_ONLY:
    mode_str = "ICM42688(Only)";
    break;
  case IMU_MODE_JY901S_ONLY:
    mode_str = "JY901S(Only)";
    break;
  case IMU_MODE_FUSION:
    mode_str = "FUSION(ICM+JY)";
    break;
  default:
    mode_str = "NONE";
    break;
  }

  snprintf(buf, size, "Mode: %s | State: [ICM:%d JY:%d] | P:%.1f R:%.1f Y:%.1f",
           mode_str, g_ImuConfig.icm42688_available,
           g_ImuConfig.jy901s_available, g_ImuData.Pitch, g_ImuData.Roll,
           g_ImuData.Yaw);
}
