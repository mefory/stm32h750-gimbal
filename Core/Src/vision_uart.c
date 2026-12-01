/**
 * @file    vision_uart.c
 * @brief   视觉数据专用串口模块实现 (UART4)
 * @details 独立处理来自 MaixCAM2 直连或 ESP32-S3 UDP 网关的二进制数据包
 *          - DMA Circular 模式高效接收
 *          - 0xAA/0xBB 双协议解析
 *          - 与 Shell 模块完全隔离，互不干扰
 */

#include "vision_uart.h"
#include "gimbal.h"
#include "trace_logger.h"
#include <string.h>

/* 外部变量 --------------------------------------------------------*/
extern UART_HandleTypeDef huart4;
extern DMA_HandleTypeDef hdma_uart4_rx;
extern Gimbal_t myGimbal;

/* 私有宏定义 -----------------------------------------------------------*/
#define VISION_RX_BUFFER_SIZE 128  ///< 接收缓冲区大小, 兼容 ESP32-S3 UDP 网关突发
#define VISION_PACKET_AA_SIZE 9    ///< 靶心坐标帧长度
#define VISION_PACKET_BB_SIZE 10   ///< 圆圈航点帧长度
#define VISION_PACKET_D0_SIZE 8    ///< PC Trace控制旁路帧长度
#define VISION_PACKET_MAX_SIZE 10  ///< 最大协议包长度

/* 私有变量 ---------------------------------------------------------*/
/// @brief 接收缓冲区 (DMA 可访问区域)
static uint8_t VisionRxBuffer[VISION_RX_BUFFER_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/// @brief 当前读取位置
static uint16_t visionRxIndex = 0;

/// @brief 包接收状态
static uint8_t pktBuffer[VISION_PACKET_MAX_SIZE];
static uint8_t pktIdx = 0;
static uint8_t pktLen = 0;
static uint8_t isPacketMode = 0;

static void VisionUart_ProcessTraceControl(const uint8_t *packet) {
  uint8_t checksum = packet[1] ^ packet[2] ^ packet[3] ^ packet[4] ^ packet[5];
  if (packet[0] != 0xD0 || packet[6] != checksum || packet[7] != 0x55) {
    return;
  }

  uint16_t arg = ((uint16_t)packet[2] << 8) | packet[3];
  switch (packet[1]) {
  case 1: /* TRACE LIVE rate */
    Trace_LiveSetRate(arg);
    break;
  case 2: /* TRACE AUTO seconds rate */
    Trace_StartAuto(packet[4], (uint32_t)arg * 1000UL);
    break;
  case 3: /* TRACE STOP */
    Trace_Stop();
    break;
  case 4: /* TRACE DUMP */
    Trace_Dump();
    break;
  case 5: /* TRACE STATUS */
    Trace_Status();
    Trace_LiveStatus();
    break;
  case 6: /* TRACE START rate */
    Trace_Start(arg);
    break;
  default:
    break;
  }
}

/* 导出函数 --------------------------------------------------------*/

/**
 * @brief  UART4 错误回调函数
 * @note   发生错误时重启 DMA 接收
 */
void VisionUart_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART4) {
    // 停止当前 DMA
    HAL_UART_DMAStop(huart);

    // 清除所有 UART 错误标志
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                     UART_CLEAR_PEF | UART_CLEAR_FEF);

    // 重置状态
    visionRxIndex = 0;
    pktIdx = 0;
    pktLen = 0;
    isPacketMode = 0;

    // 重启 DMA 循环接收
    HAL_UART_Receive_DMA(&huart4, VisionRxBuffer, VISION_RX_BUFFER_SIZE);
  }
}

/**
 * @brief  初始化视觉串口模块
 */
void VisionUart_Init(void) {
  // 启动 DMA 循环接收
  HAL_UART_Receive_DMA(&huart4, VisionRxBuffer, VISION_RX_BUFFER_SIZE);
}

/**
 * @brief  视觉串口主循环
 * @details 处理 DMA 接收缓冲区中的数据
 *          0xAA: [0xAA, XH, XL, YH, YL, SEQ, FLAGS, CSUM, 0x55]
 *          FLAGS bit0=丢失, bit1..2=控制模式, bit3..7=A4尺度码
 *          0xBB: [0xBB, CIRCLE_ID, WP_H, WP_L, XH, XL, YH, YL, CSUM, 0x55]
 */
void VisionUart_Loop(void) {
  // 计算当前 DMA 写入位置
  uint16_t dmaPos =
      VISION_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(&hdma_uart4_rx);

  // DMA 溢出检测: 如果落后超过半个缓冲区，同步到当前位置
  uint16_t behind = (dmaPos >= visionRxIndex)
                        ? (dmaPos - visionRxIndex)
                        : (VISION_RX_BUFFER_SIZE - visionRxIndex + dmaPos);
  if (behind > VISION_RX_BUFFER_SIZE / 2) {
    visionRxIndex = dmaPos;
    pktIdx = 0;
    pktLen = 0;
    isPacketMode = 0;
  }

  // 处理新数据
  while (visionRxIndex != dmaPos) {
    uint8_t ch = VisionRxBuffer[visionRxIndex];

    if (isPacketMode) {
      // 正在接收包数据
      pktBuffer[pktIdx++] = ch;

      if (pktIdx >= pktLen) {
        if (pktLen > 0 && pktBuffer[pktLen - 1] == 0x55) {
          if (pktBuffer[0] == 0xD0) {
            VisionUart_ProcessTraceControl(pktBuffer);
          } else {
            // 具体校验和与字段解析交给 Gimbal_ProcessPacket 统一处理
            Gimbal_ProcessPacket(&myGimbal, pktBuffer, pktLen);
          }
        }
        // 无论结果如何，退出包模式
        isPacketMode = 0;
        pktIdx = 0;
        pktLen = 0;
      }
    } else if (ch == 0xAA || ch == 0xBB || ch == 0xD0) {
      // 检测到包头
      isPacketMode = 1;
      pktBuffer[0] = ch;
      pktIdx = 1;
      if (ch == 0xAA)
        pktLen = VISION_PACKET_AA_SIZE;
      else if (ch == 0xBB)
        pktLen = VISION_PACKET_BB_SIZE;
      else
        pktLen = VISION_PACKET_D0_SIZE;
    }
    // 非包模式下的其他字节直接丢弃

    visionRxIndex++;
    if (visionRxIndex >= VISION_RX_BUFFER_SIZE) {
      visionRxIndex = 0;
    }
  }
}
