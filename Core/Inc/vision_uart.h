/**
 * @file    vision_uart.h
 * @brief   视觉数据专用串口模块 (UART4)
 * @details 独立处理来自 MaixCAM2 或 ESP32-S3 UDP 网关的二进制数据包
 *          0xAA 靶心帧: [0xAA, XH, XL, YH, YL, SEQ, FLAGS, CSUM, 0x55]
 *          FLAGS bit0=丢失, bit1..2=控制模式, bit3..7=A4尺度码
 *          0xBB 圆圈帧: [0xBB, CIRCLE_ID, WP_H, WP_L, XH, XL, YH, YL, CSUM, 0x55]
 *          0xD0 Trace控制: [0xD0, CMD, ARG_H, ARG_L, ARG2, SEQ, CSUM, 0x55]
 */

#ifndef __VISION_UART_H
#define __VISION_UART_H

#include "main.h"

/**
 * @brief  初始化视觉串口模块
 * @note   启动 UART4 DMA 循环接收
 */
void VisionUart_Init(void);

/**
 * @brief  视觉串口主循环
 * @note   在主循环中调用，处理接收到的二进制数据包
 */
void VisionUart_Loop(void);

/**
 * @brief  Vision UART 错误回调
 */
void VisionUart_ErrorCallback(UART_HandleTypeDef *huart);

#endif /* __VISION_UART_H */
