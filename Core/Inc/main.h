/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
/**
 * @brief 临界区保护宏（基于 BASEPRI）
 * @note  仅屏蔽优先级数值 >= 1 的中断（所有外设），
 *        不屏蔽优先级 0 的 TIM3/TIM4 步进事件 ISR。
 *        相比 __disable_irq()/__enable_irq() 全局关中断，
 *        本宏保证 Shell_Printf / Stepper_MoveAsync 等操作不会引起电机抖动。
 *
 * 使用方式：
 *   CRITICAL_SECTION_ENTER();
 *   ... 临界区代码 ...
 *   CRITICAL_SECTION_EXIT();
 *
 * 注意：不可嵌套使用（会覆盖保存的 BASEPRI 值）。
 *       __NVIC_PRIO_BITS = 4，BASEPRI 值 << (8 - 4) = << 4。
 *       写入 BASEPRI = (1 << 4) = 0x10 表示屏蔽优先级 >= 1 的中断。
 */
#define CRITICAL_SECTION_ENTER()                                          \
  uint32_t __basepri_save = __get_BASEPRI();                              \
  __set_BASEPRI((1U << (8U - __NVIC_PRIO_BITS)))

#define CRITICAL_SECTION_EXIT() __set_BASEPRI(__basepri_save)

// 传感器类型定义
#define SENSOR_TYPE_ICM42688 1
#define SENSOR_TYPE_JY901S 2

// 传感器模式选择
#define SENSOR_MODE_ICM42688_ONLY 1 // 仅 ICM42688（互补滤波）
#define SENSOR_MODE_JY901S_ONLY 2   // 仅 JY901S（内置 Kalman）
#define SENSOR_MODE_FUSION 3        // 双传感器融合

// 当前传感器模式（修改此处切换模式）
#define CURRENT_SENSOR_MODE SENSOR_MODE_JY901S_ONLY

// 兼容性定义（保留旧代码兼容）
#define CURRENT_SENSOR CURRENT_SENSOR_MODE

// 瞄准模式按键: PA0, 内部上拉, 按下接 GND
#define AIM_KEY_Pin GPIO_PIN_0
#define AIM_KEY_GPIO_Port GPIOA

// Trace 录制按键: PA1, 内部上拉, 按下接 GND
// (PCB 重绘后启用; 当前未接按键时上拉默认高电平 = 未按下, 安全)
#define TRACE_KEY_Pin GPIO_PIN_1
#define TRACE_KEY_GPIO_Port GPIOA
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
extern volatile uint8_t g_AimSearchActive;
extern volatile uint8_t g_AimSearchDir;
extern volatile uint16_t g_AimSearchDelayUs;

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
