/**
 * @file    jy901s.c
 * @brief   JY901S 9轴IMU传感器驱动实现（硬件I2C + DMA）
 * @details 通过硬件I2C2读取JY901S的姿态数据
 *          - 使用PB10/PB11作为I2C2引脚
 *          - 内置Kalman滤波，直接输出姿态角
 *          - 支持DMA非阻塞读取
 */

#include "jy901s.h"
#include <string.h>

/* ==================== 外部变量 ==================== */

extern I2C_HandleTypeDef hi2c2;

/* ==================== 全局变量 ==================== */

JY901S_Data_t jy901s_data = {0};

// DMA接收缓冲区（放在RAM_D2区域以支持DMA）
__attribute__((section(".dma_buffer"))) static uint8_t jy901s_raw_data[24];

// DMA传输完成标志
static volatile uint8_t jy901s_dma_complete = 1;
static volatile uint32_t jy901s_last_update_ms = 0;
static volatile uint32_t jy901s_error_count = 0;

/* ==================== 公共函数 ==================== */

/**
 * @brief  初始化JY901S
 * @retval 0=成功, -1=失败
 */
int JY901S_Init(void) {
  // 检测设备是否存在
  if (HAL_I2C_IsDeviceReady(&hi2c2, JY901S_I2C_ADDR << 1, 3, 100) != HAL_OK) {
    return -1;
  }

  // 清零数据
  memset(&jy901s_data, 0, sizeof(JY901S_Data_t));
  jy901s_dma_complete = 1;
  jy901s_last_update_ms = 0;
  jy901s_error_count = 0;

  return 0;
}

/**
 * @brief  读取传感器数据（使用DMA非阻塞）
 * @note   读取24字节数据：加速度(6) + 陀螺(6) + 磁场(6) + 角度(6)
 */
void JY901S_Read_Data(void) {
  // 如果上次DMA传输未完成，先处理上次数据
  if (!jy901s_dma_complete) {
    return; // 跳过本次读取
  }

  // 启动DMA读取
  jy901s_dma_complete = 0;
  if (HAL_I2C_Mem_Read_DMA(&hi2c2, JY901S_I2C_ADDR << 1, JY901S_REG_AX,
                           I2C_MEMADD_SIZE_8BIT, jy901s_raw_data,
                           24) != HAL_OK) {
    // 读取失败，标记完成以允许下次重试
    jy901s_dma_complete = 1;
    return;
  }
}

/**
 * @brief  I2C DMA接收完成回调
 * @note   在此函数中解析数据
 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
  if (hi2c->Instance == I2C2) {
    // 解析数据
    // 加速度 (16g量程)
    int16_t ax = (int16_t)((jy901s_raw_data[1] << 8) | jy901s_raw_data[0]);
    int16_t ay = (int16_t)((jy901s_raw_data[3] << 8) | jy901s_raw_data[2]);
    int16_t az = (int16_t)((jy901s_raw_data[5] << 8) | jy901s_raw_data[4]);

    jy901s_data.AccX = (float)ax / 32768.0f * 16.0f;
    jy901s_data.AccY = (float)ay / 32768.0f * 16.0f;
    jy901s_data.AccZ = (float)az / 32768.0f * 16.0f;

    // 陀螺 (2000dps量程)
    int16_t gx = (int16_t)((jy901s_raw_data[7] << 8) | jy901s_raw_data[6]);
    int16_t gy = (int16_t)((jy901s_raw_data[9] << 8) | jy901s_raw_data[8]);
    int16_t gz = (int16_t)((jy901s_raw_data[11] << 8) | jy901s_raw_data[10]);

    jy901s_data.GyroX = (float)gx / 32768.0f * 2000.0f;
    jy901s_data.GyroY = (float)gy / 32768.0f * 2000.0f;
    jy901s_data.GyroZ = (float)gz / 32768.0f * 2000.0f;

    // 磁场 (原始值)
    int16_t hx = (int16_t)((jy901s_raw_data[13] << 8) | jy901s_raw_data[12]);
    int16_t hy = (int16_t)((jy901s_raw_data[15] << 8) | jy901s_raw_data[14]);
    int16_t hz = (int16_t)((jy901s_raw_data[17] << 8) | jy901s_raw_data[16]);

    jy901s_data.MagX = (float)hx;
    jy901s_data.MagY = (float)hy;
    jy901s_data.MagZ = (float)hz;

    // 角度 (180度量程)
    int16_t roll = (int16_t)((jy901s_raw_data[19] << 8) | jy901s_raw_data[18]);
    int16_t pitch = (int16_t)((jy901s_raw_data[21] << 8) | jy901s_raw_data[20]);
    int16_t yaw = (int16_t)((jy901s_raw_data[23] << 8) | jy901s_raw_data[22]);

    jy901s_data.Roll = (float)roll / 32768.0f * 180.0f;
    jy901s_data.Pitch = (float)pitch / 32768.0f * 180.0f;
    jy901s_data.Yaw = (float)yaw / 32768.0f * 180.0f;

    // 归一化航向到 0-360
    while (jy901s_data.Yaw < 0)
      jy901s_data.Yaw += 360.0f;
    while (jy901s_data.Yaw >= 360.0f)
      jy901s_data.Yaw -= 360.0f;

    jy901s_last_update_ms = HAL_GetTick();

    // 标记传输完成
    jy901s_dma_complete = 1;
  }
}

/**
 * @brief I2C错误回调
 * @note  传输失败时必须释放忙标志，否则后续读取会永久停止
 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
  if (hi2c->Instance == I2C2) {
    jy901s_error_count++;
    jy901s_dma_complete = 1;
  }
}

/**
 * @brief  检查数据是否就绪
 */
uint8_t JY901S_DataReady(void) { return jy901s_dma_complete; }

uint32_t JY901S_GetLastUpdateMs(void) { return jy901s_last_update_ms; }

uint32_t JY901S_GetErrorCount(void) { return jy901s_error_count; }
