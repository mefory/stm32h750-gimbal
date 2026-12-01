#ifndef __SHELL_H
#define __SHELL_H

/**
 * @file    shell.h
 * @brief   串口命令行交互模块
 * @details 基于UART DMA和RingBuffer实现的非阻塞命令行工具
 *          包含命令解析、参数处理和格式化输出功能
 */

#include "main.h"

/**
 * @brief  Shell模块初始化
 * @note   启动UART DMA接收，打印欢迎信息
 */
void Shell_Init(void);

/**
 * @brief  Shell主循环
 * @note   必须在主循环中周期性调用
 *         1. 处理RX缓冲区中的新字符
 *         2. 解析并执行命令
 *         3. 处理TX RingBuffer的数据发送
 */
void Shell_Loop(void);

/**
 * @brief  Shell格式化输出（类似printf）
 * @param  format: 格式化字符串
 * @param  ...: 可变参数
 * @note   线程安全：使用临界区保护Tx RingBuffer
 *         非阻塞：数据写入缓冲区后由DMA后台发送
 */
void Shell_Printf(const char *format, ...);

/**
 * @brief Atomically enqueue binary bytes for USART1 DMA transmission.
 * @return Number of bytes accepted, or 0 if the complete frame does not fit.
 */
uint16_t Shell_WriteBinary(const uint8_t *data, uint16_t len);

/**
 * @brief  Shell 错误回调
 */
void Shell_ErrorCallback(UART_HandleTypeDef *huart);

#endif /* __SHELL_H */
