/**
 * @file    shell.c
 * @brief   串口命令行交互模块实现
 * @details 支持DMA收发、命令自动解析、参数提取等功能
 *          所有的命令处理均在Shell_Loop中串行执行，无需担心重入问题
 */

#include "shell.h"
#include "gimbal.h"
#include "imu_adapter.h"
#include "logger.h"
#include "trace_logger.h"
#include "visual_servo.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 外部变量 --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern Gimbal_t myGimbal;

/* 私有宏定义 -----------------------------------------------------------*/
#define RX_BUFFER_SIZE 256
#define TX_BUFFER_SIZE 1024
#define CMD_MAX_LEN 64
#define DMA_TX_CHUNK_SIZE 128

/* 私有变量 ---------------------------------------------------------*/
// 接收相关
static uint8_t RxBuffer[RX_BUFFER_SIZE] __attribute__((section(".dma_buffer")));
static uint16_t rxIndex = 0;
static char cmdBuffer[CMD_MAX_LEN];
static uint8_t cmdPos = 0;

// 发送环形缓冲区
static uint8_t TxRingBuffer[TX_BUFFER_SIZE]
    __attribute__((section(".dma_buffer")));
static volatile uint16_t txHead = 0;
static volatile uint16_t txTail = 0;
static uint8_t DmaTxBuffer[DMA_TX_CHUNK_SIZE]
    __attribute__((section(".dma_buffer"))); // 当前DMA传输缓冲区

/* 私有函数原型
 * ---------------------------------------------------------------*/
static void Shell_ProcessCommand(char *cmd);
static void Shell_ProcessTx(void);
static float MyAtof(const char *s);
static void StrToUpper(char *str);
static void Shell_PrintFloat(float val);
static const char *TrackModeToString(TrackMode_t mode);
static const char *AimModeToString(AimMode_t mode);

/**
 * @brief  命令处理函数前向声明
 */
static void Cmd_Help(void);
static void Cmd_Status(void);
static void Cmd_Imu(void);
static void Cmd_Home(void);
static void Cmd_Goto(void);
static void Cmd_Mode(void);
static void Cmd_Speed(void);
static void Cmd_Log(void);
static void Cmd_Trace(void);
static void Cmd_Pid(void);
static void Cmd_Track(void);
static void Cmd_TrackMode(void);
static void Cmd_Motor(void);
static void Cmd_VsDebug(void);
static void Cmd_Aim(void);
static void Cmd_Stab(void);
static void Cmd_VsAdapt(void);

/**
 * @brief  Shell命令结构体
 */
typedef void (*CmdHandler)(void);
typedef struct {
  const char *name;
  CmdHandler handler;
  const char *help;
} ShellCmd_t;

/**
 * @brief  命令注册表
 * @note   新增命令请在此处添加
 */
static const ShellCmd_t cmdTable[] = {
    {"HELP", Cmd_Help, "Show this list"},
    {"STATUS", Cmd_Status, "Show gimbal status"},
    {"IMU", Cmd_Imu, "Show IMU data"},
    {"HOME", Cmd_Home, "Set current position as home (0,0)"},
    {"GOTO", Cmd_Goto, "Move to angles (GOTO <pan> <tilt>)"},
    {"MODE", Cmd_Mode, "Set mode (smooth|fast|ultra)"},
    {"SPEED", Cmd_Speed, "Set speed (SPEED <min> <max>)"},
    {"LOG", Cmd_Log, "Log manager (LOG <READ|CLEAR|TEST>)"},
    {"TRACE", Cmd_Trace, "Trace recorder (TRACE <AUTO|LIVE|DUMP|STATUS>)"},
    {"PID", Cmd_Pid, "PID params (PID [KP|KI|KD <p> <t>] [DEAD <px>])"},
    {"TRACK", Cmd_Track, "Show visual servo tracking status"},
    {"TRACKMODE", Cmd_TrackMode, "Show 0xAA/0xBB tracking mode state"},
    {"AIM", Cmd_Aim, "Set aim mode (AIM <SEARCH|CENTER|CIRCLE6>)"},
    {"MOTOR", Cmd_Motor, "Show motor wiring & microstep config"},
    {"VSDEBUG", Cmd_VsDebug, "Visual servo realtime debug (VSDEBUG <0|1>)"},
    {"STAB", Cmd_Stab, "Pan gyro feedforward (STAB [ON|OFF|GAIN <value>])"},
    {"VSADAPT", Cmd_VsAdapt, "A4 range gain (VSADAPT [ON|OFF|CAL|STATUS])"},
    {NULL, NULL, NULL} // 结束标记
};

/* 导出函数 --------------------------------------------------------*/

/**
 * @brief  UART错误回调函数
 * @param  huart: UART句柄
 * @note   发生错误（如Overrun）时重启DMA接收，防止Shell死锁
 */
void Shell_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    // 停止当前 DMA
    HAL_UART_DMAStop(huart);

    // 清除所有 UART 错误标志
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                     UART_CLEAR_PEF | UART_CLEAR_FEF);

    // 重置接收索引，与 DMA 同步
    rxIndex = 0;
    cmdPos = 0;

    // 重启 DMA 循环接收
    HAL_UART_Receive_DMA(&huart1, RxBuffer, RX_BUFFER_SIZE);
  }
}

/**
 * @brief  Shell模块初始化
 * @note   配置DMA接收并打印启动信息
 */
void Shell_Init(void) {
  // 启动DMA循环接收模式
  HAL_UART_Receive_DMA(&huart1, RxBuffer, RX_BUFFER_SIZE);
  Shell_Printf("\r\n=== STM32H7 Gimbal Shell Ready ===\r\n");
  Shell_Printf("Type 'HELP' for commands.\r\n");
}

/**
 * @brief  Shell主循环
 * @details 处理RX接收数据和TX发送数据
 *          1. 检查RX DMA位置，读取新字符
 *          2. 处理回显、退格和回车换行
 *          3. 触发命令解析
 *          4. 驱动TX DMA发送
 */
void Shell_Loop(void) {
  // 1. 处理接收
  // 计算当前DMA写入位置（NDTR向下计数）
  uint16_t dmaPos = RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);

  // DMA 溢出检测: 如果 rxIndex 落后超过半个缓冲区，说明 DMA 已经套圈
  // 丢弃旧数据，直接同步到当前 DMA 位置
  uint16_t behind = (dmaPos >= rxIndex) ? (dmaPos - rxIndex)
                                        : (RX_BUFFER_SIZE - rxIndex + dmaPos);
  if (behind > RX_BUFFER_SIZE / 2) {
    rxIndex = dmaPos; // 强制同步，丢弃溢出数据
  }

  // 处理新数据
  while (rxIndex != dmaPos) {
    uint8_t ch = RxBuffer[rxIndex];

    // --- 文本命令处理 ---
    if (ch == 0x08 || ch == 0x7F) { // 处理退格键
      if (cmdPos > 0) {
        cmdPos--;
        Shell_Printf("\b \b"); // 视觉回退
      }
    }
    // 处理换行
    else if (ch == '\n' || ch == '\r') {
      if (cmdPos > 0) {
        cmdBuffer[cmdPos] = '\0'; // 添加字符串结束符
        Shell_Printf("\r\n");     // 回显换行
        Shell_ProcessCommand(cmdBuffer);
        cmdPos = 0;
      } else {
        Shell_Printf("\r\n");
      }
    }
    // 普通字符
    else if (cmdPos < CMD_MAX_LEN - 1) {
      if (ch >= 32 && ch <= 126) { // 仅处理可打印字符
        cmdBuffer[cmdPos++] = ch;
        // 回显字符
        char echo[2] = {ch, 0};
        Shell_Printf(echo);
      }
    }

    rxIndex++;
    if (rxIndex >= RX_BUFFER_SIZE) {
      rxIndex = 0;
    }
  }

  // 2. 处理发送
  Shell_ProcessTx();
}

/**
 * @brief  Shell格式化输出
 * @param  format: 格式化字符串
 * @param  ...: 参数列表
 * @note   写入RingBuffer，若Buffer满则丢弃剩余数据
 *         函数主要是CPU操作，不涉及阻塞等待
 */
void Shell_Printf(const char *format, ...) {
  char temp[128]; // 优化3: 减小临时缓冲区大小
  va_list args;
  va_start(args, format);
  int len = vsnprintf(temp, sizeof(temp), format, args);
  va_end(args);

  if (len <= 0)
    return;
  if (len > (int)sizeof(temp))
    len = sizeof(temp); // 防止截断后长度错误

  // 临界区保护 Ring Buffer 操作（BASEPRI,不屏蔽 TIM3/TIM4 步进 ISR）
  CRITICAL_SECTION_ENTER();
  for (int i = 0; i < len; i++) {
    uint16_t nextHead = (txHead + 1) % TX_BUFFER_SIZE;
    if (nextHead != txTail) {
      TxRingBuffer[txHead] = temp[i];
      txHead = nextHead;
    } else {
      break; // 缓冲区已满，丢弃剩余数据
    }
  }
  CRITICAL_SECTION_EXIT();
}

uint16_t Shell_WriteBinary(const uint8_t *data, uint16_t len) {
  if (data == NULL || len == 0 || len >= TX_BUFFER_SIZE) {
    return 0;
  }

  CRITICAL_SECTION_ENTER();
  uint16_t used = (txHead >= txTail)
                      ? (txHead - txTail)
                      : (TX_BUFFER_SIZE - txTail + txHead);
  uint16_t free_bytes = TX_BUFFER_SIZE - used - 1U;
  if (len > free_bytes) {
    CRITICAL_SECTION_EXIT();
    return 0;
  }
  for (uint16_t i = 0; i < len; ++i) {
    TxRingBuffer[txHead] = data[i];
    txHead = (txHead + 1U) % TX_BUFFER_SIZE;
  }
  CRITICAL_SECTION_EXIT();
  return len;
}

/* 私有函数 ---------------------------------------------------------*/

static void Shell_ProcessTx(void) {
  // 检查串口是否忙碌
  if (huart1.gState != HAL_UART_STATE_READY) {
    return;
  }

  // 检查是否有数据需要发送
  if (txHead == txTail) {
    return;
  }

  // 准备DMA数据
  uint16_t count = 0;
  while (txTail != txHead && count < DMA_TX_CHUNK_SIZE) {
    DmaTxBuffer[count++] = TxRingBuffer[txTail];
    txTail = (txTail + 1) % TX_BUFFER_SIZE;
  }

  // 启动DMA传输
  if (count > 0) {
    // 如果必要则清理D-Cache（如果DmaTxBuffer位于可缓存区域）
    // SCB_CleanDCache_by_Addr((uint32_t*)DmaTxBuffer, count);
    // 假设MPU配置为不可缓存或缓冲区位于SRAM1/2/3

    HAL_UART_Transmit_DMA(&huart1, DmaTxBuffer, count);
  }
}

/**
 * @brief  打印浮点数
 * @param  val: 浮点数值
 * @note   避免使用标准库printf("%f")以节省栈空间和Flash
 */
static void Shell_PrintFloat(float val) {
  if (val < 0) {
    Shell_Printf("-");
    val = -val;
  }
  int integer = (int)val;
  int fraction = (int)((val - integer) * 100 + 0.5f); // 优化4: 四舍五入
  if (fraction >= 100) {                              // 处理进位情况
    integer++;
    fraction = 0;
  }
  Shell_Printf("%d.%02d", integer, fraction);
}

/**
 * @brief  追踪模式枚举转字符串
 */
static const char *TrackModeToString(TrackMode_t mode) {
  switch (mode) {
  case TRACK_MODE_IDLE:
    return "IDLE";
  case TRACK_MODE_TARGET:
    return "TARGET";
  case TRACK_MODE_CIRCLE:
    return "CIRCLE";
  default:
    return "UNKNOWN";
  }
}

/**
 * @brief  瞄准任务模式枚举转字符串
 */
static const char *AimModeToString(AimMode_t mode) {
  switch (mode) {
  case AIM_MODE_SEARCH:
    return "SEARCH";
  case AIM_MODE_CENTER:
    return "CENTER";
  case AIM_MODE_CIRCLE6:
    return "CIRCLE6";
  default:
    return "UNKNOWN";
  }
}

/* 优化2: 各命令处理函数实现 */

/**
 * @brief  HELP命令：显示命令列表
 */
static void Cmd_Help(void) {
  Shell_Printf("Commands:\r\n");
  for (int i = 0; cmdTable[i].name != NULL; i++) {
    Shell_Printf("  %-8s - %s\r\n", cmdTable[i].name, cmdTable[i].help);
  }
}

/**
 * @brief  STATUS命令：显示云台状态
 */
static void Cmd_Status(void) {
  Shell_Printf("Gimbal Status:\r\n");
  // 优化4: 统一使用 Shell_PrintFloat
  Shell_Printf("  Pan:  ");
  Shell_PrintFloat(myGimbal.CurrentPos.pan);
  Shell_Printf("\r\n");
  Shell_Printf("  Tilt: ");
  Shell_PrintFloat(myGimbal.CurrentPos.tilt);
  Shell_Printf("\r\n");
}

/**
 * @brief  IMU命令：显示IMU数据
 */
static void Cmd_Imu(void) {
  Shell_Printf("IMU Data:\r\n");
  Shell_Printf("  Acc:  X=");
  Shell_PrintFloat(g_ImuData.AccX);
  Shell_Printf(" Y=");
  Shell_PrintFloat(g_ImuData.AccY);
  Shell_Printf(" Z=");
  Shell_PrintFloat(g_ImuData.AccZ);
  Shell_Printf(" g\r\n");

  Shell_Printf("  Gyro: X=");
  Shell_PrintFloat(g_ImuData.GyroX);
  Shell_Printf(" Y=");
  Shell_PrintFloat(g_ImuData.GyroY);
  Shell_Printf(" Z=");
  Shell_PrintFloat(g_ImuData.GyroZ);
  Shell_Printf(" dps\r\n");

  Shell_Printf("  Angle: Pitch=");
  Shell_PrintFloat(g_ImuData.Pitch);
  Shell_Printf(" Roll=");
  Shell_PrintFloat(g_ImuData.Roll);
  Shell_Printf(" Yaw=");
  Shell_PrintFloat(g_ImuData.Yaw);
  Shell_Printf("\r\n");
}

/**
 * @brief  HOME命令：设置当前位置为原点
 */
static void Cmd_Home(void) {
  Gimbal_SetHome(&myGimbal);
  Shell_Printf("Home position set to (0, 0)\r\n");
}

/**
 * @brief  GOTO命令：移动到指定角度
 * @note   用法: GOTO <pan> <tilt>
 */
static void Cmd_Goto(void) {
  char *arg1 = strtok(NULL, " ");
  char *arg2 = strtok(NULL, " ");

  if (arg1 && arg2) {
    float p = MyAtof(arg1);
    float t = MyAtof(arg2);

    Shell_Printf("Moving to Pan=");
    Shell_PrintFloat(p);
    Shell_Printf(", Tilt=");
    Shell_PrintFloat(t);
    Shell_Printf("...\r\n");

    Point2D_t target = {p, t};
    Gimbal_Control(&myGimbal, target);
    Shell_Printf("Done.\r\n");
  } else {
    Shell_Printf("Error: Usage: GOTO <pan> <tilt>\r\n");
  }
}

/**
 * @brief  MODE命令：设置运动模式
 * @note   用法: MODE <smooth|fast|ultra>
 */
static void Cmd_Mode(void) {
  char *arg1 = strtok(NULL, " ");
  if (arg1) {
    StrToUpper(arg1);
    if (strcmp(arg1, "SMOOTH") == 0) {
      myGimbal.AxisPan.MinSpeedDelay = 500;
      myGimbal.AxisPan.MaxSpeedDelay = 2000;
      myGimbal.AxisPan.AccelSteps = 1200;
      myGimbal.AxisTilt.MinSpeedDelay = 500;
      myGimbal.AxisTilt.MaxSpeedDelay = 2000;
      myGimbal.AxisTilt.AccelSteps = 1200;
      Shell_Printf("Mode: SMOOTH (500Hz-2kHz, long accel)\r\n");
    } else if (strcmp(arg1, "FAST") == 0) {
      myGimbal.AxisPan.MinSpeedDelay = 200;
      myGimbal.AxisPan.MaxSpeedDelay = 1500;
      myGimbal.AxisPan.AccelSteps = 600;
      myGimbal.AxisTilt.MinSpeedDelay = 200;
      myGimbal.AxisTilt.MaxSpeedDelay = 1500;
      myGimbal.AxisTilt.AccelSteps = 600;
      Shell_Printf("Mode: FAST (660Hz-5kHz, medium accel)\r\n");
    } else if (strcmp(arg1, "ULTRA") == 0) {
      myGimbal.AxisPan.MinSpeedDelay = 1000;
      myGimbal.AxisPan.MaxSpeedDelay = 4000;
      myGimbal.AxisPan.AccelSteps = 1600;
      myGimbal.AxisTilt.MinSpeedDelay = 1000;
      myGimbal.AxisTilt.MaxSpeedDelay = 4000;
      myGimbal.AxisTilt.AccelSteps = 1600;
      Shell_Printf("Mode: ULTRA (250Hz-1kHz, ultra smooth)\r\n");
    } else {
      Shell_Printf("Error: Usage: MODE <smooth|fast|ultra>\r\n");
    }
  } else {
    Shell_Printf("Current: Min=%d, Max=%d, Accel=%d\r\n",
                 myGimbal.AxisPan.MinSpeedDelay, myGimbal.AxisPan.MaxSpeedDelay,
                 myGimbal.AxisPan.AccelSteps);
  }
}

/**
 * @brief  SPEED命令：手动设置速度延时
 * @note   用法: SPEED <min> <max>
 */
static void Cmd_Speed(void) {
  char *arg1 = strtok(NULL, " ");
  char *arg2 = strtok(NULL, " ");

  if (arg1 && arg2) {
    int min_d = atoi(arg1);
    int max_d = atoi(arg2);
    myGimbal.AxisPan.MinSpeedDelay = min_d;
    myGimbal.AxisPan.MaxSpeedDelay = max_d;
    myGimbal.AxisTilt.MinSpeedDelay = min_d;
    myGimbal.AxisTilt.MaxSpeedDelay = max_d;
    Shell_Printf("Speed updated: MinDelay=%d, MaxDelay=%d\r\n", min_d, max_d);
  } else {
    Shell_Printf("Error: Usage: SPEED <min_delay_us> <max_delay_us>\r\n");
  }
}

/**
 * @brief  LOG命令：日志管理
 * @note   用法: LOG <READ|CLEAR|TEST>
 */
static void Cmd_Log(void) {
  char *arg1 = strtok(NULL, " ");
  if (arg1) {
    if (strcmp(arg1, "CLEAR") == 0) {
      Logger_Clear();
    } else if (strcmp(arg1, "READ") == 0 || strcmp(arg1, "DUMP") == 0) {
      Logger_Dump();
    } else if (strcmp(arg1, "TEST") == 0) {
      char *arg2 = strtok(NULL, " ");
      if (arg2)
        Logger_Print("TEST: %s\r\n", arg2);
      else
        Logger_Print("TEST MESSAGE %d\r\n", HAL_GetTick());
      Shell_Printf("Logged test message.\r\n");
    } else {
      Shell_Printf("Usage: LOG <READ|CLEAR|TEST>\r\n");
    }
  } else {
    Shell_Printf("Usage: LOG <READ|CLEAR|TEST>\r\n");
  }
}

/**
 * @brief  TRACE命令：结构化轨迹记录管理
 * @note   用法:
 *   TRACE START [50|100]  擦除1MB并开始记录 (默认100Hz)
 *   TRACE AUTO [sec] [50|100]  限时记录, 默认60秒100Hz
 *   TRACE STOP            停止记录, 固化record_count
 *   TRACE DUMP            二进制流输出全部记录到UART1
 *   TRACE CLEAR           擦除trace区
 *   TRACE STATUS          显示状态
 *   TRACE LIVE [0|50|100|STATUS]  实时二进制遥测
 */
static void Cmd_Trace(void) {
  char *arg1 = strtok(NULL, " ");
  if (arg1 == NULL) {
    Trace_Status();
    return;
  }
  if (strcmp(arg1, "START") == 0 || strcmp(arg1, "start") == 0) {
    char *arg2 = strtok(NULL, " ");
    uint32_t rate = 100;
    if (arg2) rate = (uint32_t)atoi(arg2);
    if (rate != 50 && rate != 100) {
      Shell_Printf("Rate must be 50 or 100, using 100.\r\n");
      rate = 100;
    }
    Trace_Start(rate);
  } else if (strcmp(arg1, "AUTO") == 0 || strcmp(arg1, "auto") == 0) {
    char *arg2 = strtok(NULL, " ");
    char *arg3 = strtok(NULL, " ");
    uint32_t seconds = arg2 ? (uint32_t)atoi(arg2) : 60;
    uint32_t rate = arg3 ? (uint32_t)atoi(arg3) : 100;
    if (seconds == 0) seconds = 60;
    if (rate != 50 && rate != 100) {
      Shell_Printf("Rate must be 50 or 100, using 100.\r\n");
      rate = 100;
    }
    Trace_StartAuto(rate, seconds * 1000UL);
  } else if (strcmp(arg1, "STOP") == 0 || strcmp(arg1, "stop") == 0) {
    Trace_Stop();
  } else if (strcmp(arg1, "DUMP") == 0 || strcmp(arg1, "dump") == 0) {
    Trace_Dump();
  } else if (strcmp(arg1, "CLEAR") == 0 || strcmp(arg1, "clear") == 0) {
    Trace_Clear();
  } else if (strcmp(arg1, "STATUS") == 0 || strcmp(arg1, "status") == 0) {
    Trace_Status();
    Trace_LiveStatus();
  } else if (strcmp(arg1, "LIVE") == 0 || strcmp(arg1, "live") == 0) {
    char *arg2 = strtok(NULL, " ");
    if (arg2 == NULL || strcmp(arg2, "STATUS") == 0 ||
        strcmp(arg2, "status") == 0) {
      Trace_LiveStatus();
    } else {
      Trace_LiveSetRate((uint32_t)atoi(arg2));
    }
  } else {
    Shell_Printf("Usage: TRACE <START [50|100]|AUTO [sec] [50|100]|STOP|DUMP|CLEAR|STATUS|LIVE [0|50|100]>\r\n");
  }
}

/**
 * @brief  PID命令：显示/设置PID参数
 * @note   用法: PID - 显示当前参数
 *         PID KP <pan> <tilt> - 设置比例系数
 *         PID KI <pan> <tilt> - 设置积分系数
 *         PID KD <pan> <tilt> - 设置微分系数
 *         PID DEAD <px> - 设置死区像素
 */
static void Cmd_Pid(void) {
  char *arg1 = strtok(NULL, " ");

  if (arg1 == NULL) {
    // 速度环模式 (PID已弃用)
    Shell_Printf("Visual Servo (Velocity Loop):\r\n");
    Shell_Printf("  Deadzone: ");
    Shell_PrintFloat(g_VisualServo.DeadzonePx);
    Shell_Printf(" px\r\n");
    Shell_Printf("  Pan : delay=%lu us", g_VisualServo.CurDelayPan);
    if (g_VisualServo.CurDelayPan > 0) {
      Shell_Printf(" (%lu Hz)", 1000000u / g_VisualServo.CurDelayPan);
    }
    Shell_Printf(" dir=%u act=%u\r\n",
                 g_VisualServo.CurDirPan, g_VisualServo.VelActivePan);
    Shell_Printf("  Tilt: delay=%lu us", g_VisualServo.CurDelayTilt);
    if (g_VisualServo.CurDelayTilt > 0) {
      Shell_Printf(" (%lu Hz)", 1000000u / g_VisualServo.CurDelayTilt);
    }
    Shell_Printf(" dir=%u act=%u\r\n",
                 g_VisualServo.CurDirTilt, g_VisualServo.VelActiveTilt);
    return;
  }

  StrToUpper(arg1);

  if (strcmp(arg1, "KP") == 0 || strcmp(arg1, "KI") == 0 ||
      strcmp(arg1, "KD") == 0) {
    Shell_Printf("PID params deprecated (using velocity loop). "
                 "Use SPEED to adjust step rate.\r\n");
  } else if (strcmp(arg1, "DEAD") == 0) {
    char *arg2 = strtok(NULL, " ");
    if (arg2) {
      float deadzone = MyAtof(arg2);
      VisualServo_SetDeadzone(deadzone);
      Shell_Printf("Deadzone set: ");
      Shell_PrintFloat(deadzone);
      Shell_Printf(" px\r\n");
    } else {
      Shell_Printf("Usage: PID DEAD <pixels>\r\n");
    }
  } else if (strcmp(arg1, "RESET") == 0) {
    VisualServo_Reset();
    Shell_Printf("PID state reset.\r\n");
  } else {
    Shell_Printf("Usage: PID [KP|KI|KD <p> <t>] [DEAD <px>] [RESET]\r\n");
  }
}

/**
 * @brief  TRACK命令：显示视觉伺服跟踪状态
 */
static void Cmd_Track(void) {
  Shell_Printf("Visual Servo Status:\r\n");
  Shell_Printf("  Track Mode:  %s\r\n", TrackModeToString(g_TrackMode));
  Shell_Printf("  Target Lost: %s", g_VisualServo.TargetLost ? "YES" : "NO");
  if (g_VisualServo.TargetLost) {
    Shell_Printf(" (lost %lu frames)", g_VisualServo.LostCounter);
  }
  Shell_Printf("\r\n");

  Shell_Printf("  Pixel Error: X=");
  Shell_PrintFloat(g_VisualServo.ErrPixelX);
  Shell_Printf(" Y=");
  Shell_PrintFloat(g_VisualServo.ErrPixelY);
  Shell_Printf(" px\r\n");

  Shell_Printf("  Velocity:    Pan=%lu us", g_VisualServo.CurDelayPan);
  if (g_VisualServo.CurDelayPan > 0) {
    Shell_Printf(" (%lu Hz)", 1000000u / g_VisualServo.CurDelayPan);
  }
  Shell_Printf(" dir=%u act=%u\r\n",
               g_VisualServo.CurDirPan, g_VisualServo.VelActivePan);
  Shell_Printf("               Tilt=%lu us", g_VisualServo.CurDelayTilt);
  if (g_VisualServo.CurDelayTilt > 0) {
    Shell_Printf(" (%lu Hz)", 1000000u / g_VisualServo.CurDelayTilt);
  }
  Shell_Printf(" dir=%u act=%u\r\n",
               g_VisualServo.CurDirTilt, g_VisualServo.VelActiveTilt);

  Shell_Printf("  Gimbal Pos:  Pan=");
  Shell_PrintFloat(myGimbal.CurrentPos.pan);
  Shell_Printf(" Tilt=");
  Shell_PrintFloat(myGimbal.CurrentPos.tilt);
  Shell_Printf(" deg\r\n");
}

/**
 * @brief  TRACKMODE命令：显示视觉帧驱动的追踪模式状态
 */
static void Cmd_TrackMode(void) {
  Shell_Printf("Track Mode State:\r\n");
  Shell_Printf("  Aim:     %s\r\n", AimModeToString(g_AimMode));
  Shell_Printf("  Mode:    %s\r\n", TrackModeToString(g_TrackMode));
  if (g_LastFrameTick == 0) {
    Shell_Printf("  Last:    never\r\n");
  } else {
    Shell_Printf("  Last:    %lu ms ago\r\n", HAL_GetTick() - g_LastFrameTick);
  }
  Shell_Printf("  Vision:  X=%u Y=%u Lost=%u\r\n",
               g_VisionX, g_VisionY, g_VisionLost);
  Shell_Printf("  Circle:  ID=%u WP=%u\r\n", g_CircleId, g_WaypointIdx);
}

/**
 * @brief  AIM命令：切换瞄准任务模式并同步给 MaixCAM2
 * @note   用法: AIM <SEARCH|CENTER|CIRCLE6>
 */
static void Cmd_Aim(void) {
  char *arg1 = strtok(NULL, " ");
  if (!arg1) {
    Shell_Printf("Aim mode: %s\r\n", AimModeToString(g_AimMode));
    Shell_Printf("Usage: AIM <SEARCH|CENTER|CIRCLE6>\r\n");
    return;
  }

  StrToUpper(arg1);
  AimMode_t mode;
  if (strcmp(arg1, "SEARCH") == 0) {
    mode = AIM_MODE_SEARCH;
  } else if (strcmp(arg1, "CENTER") == 0) {
    mode = AIM_MODE_CENTER;
  } else if (strcmp(arg1, "CIRCLE6") == 0) {
    mode = AIM_MODE_CIRCLE6;
  } else {
    Shell_Printf("Error: Usage: AIM <SEARCH|CENTER|CIRCLE6>\r\n");
    return;
  }

  if (!AimMode_Set(mode)) {
    Shell_Printf("Error: invalid aim mode\r\n");
  }
}

/**
 * @brief  MOTOR命令：显示电机引脚映射与细分配置
 * @note   只读展示，固定 16 细分（MS1=1, MS2=1 -> 3200 步/圈）
 *         引脚对应关系硬编码于 main.c，此处仅做状态汇报
 */
static void Cmd_Motor(void) {
  Shell_Printf("Motor Config (TMC2209, 1/16 microstep):\r\n");
  Shell_Printf("  Pan : STEP=PC6 TIM3_CH1, DIR=PD1, EN=PD4, MS1=PD5, MS2=PD6, "
               "CLK=GND\r\n");
  Shell_Printf("  Tilt: STEP=PD14 TIM4_CH3, DIR=PD3, EN=PD7, MS1=PD8, MS2=PD9, "
               "CLK=GND\r\n");
  Shell_Printf("  StepsPerRev: Pan=%lu, Tilt=%lu\r\n",
               myGimbal.AxisPan.StepsPerRev, myGimbal.AxisTilt.StepsPerRev);
}

/**
 * @brief  VSDEBUG命令：开启/关闭视觉伺服实时诊断打印
 * @note   用法: VSDEBUG <0|1>
 *         开启后每 ~20 帧打印一行视觉链路变量:
 *         x,y=原始坐标 | ePx,ePy=像素误差 | dP,dT=角度误差 | oP,oT=PID输出 | dirP,dirT=电机方向
 *         用于定位方向反转、坐标异常等问题
 */
static void Cmd_VsDebug(void) {
  char *arg1 = strtok(NULL, " ");
  if (arg1) {
    int val = atoi(arg1);
    g_VisualServoDebug = val ? 1 : 0;
    Shell_Printf("Visual servo debug: %s\r\n",
                 g_VisualServoDebug ? "ON" : "OFF");
    if (g_VisualServoDebug) {
      Shell_Printf("Format: [VS] x y | ePx ePy | Pan vis/ff/out/age | Tilt\r\n");
      Shell_Printf("  x,y   = target pixel coord (target right => x>320)\r\n");
      Shell_Printf("  ePx/y = pixel error vs center\r\n");
      Shell_Printf("  dP/dT = angle error (deg)\r\n");
      Shell_Printf("  oP/oT = PID output (deg, sign => motor dir)\r\n");
    }
  } else {
    Shell_Printf("Visual servo debug: %s (Usage: VSDEBUG <0|1>)\r\n",
                 g_VisualServoDebug ? "ON" : "OFF");
  }
}

/**
 * @brief STAB命令：配置JY901S底盘角速度到Pan轴的前馈
 */
static void Cmd_Stab(void) {
  char *arg1 = strtok(NULL, " ");

  if (arg1 != NULL && strcmp(arg1, "ON") == 0) {
    VisualServo_SetPanFeedforwardEnabled(1);
  } else if (arg1 != NULL && strcmp(arg1, "OFF") == 0) {
    VisualServo_SetPanFeedforwardEnabled(0);
  } else if (arg1 != NULL && strcmp(arg1, "GAIN") == 0) {
    char *arg2 = strtok(NULL, " ");
    if (arg2 == NULL) {
      Shell_Printf("Error: Usage: STAB GAIN <-2.0..2.0>\r\n");
      return;
    }
    VisualServo_SetPanFeedforwardGain(MyAtof(arg2));
  } else if (arg1 != NULL && strcmp(arg1, "STATUS") != 0) {
    Shell_Printf("Error: Usage: STAB [ON|OFF|STATUS|GAIN <value>]\r\n");
    return;
  }

  Shell_Printf("Pan feedforward: %s | gain=",
               VisualServo_GetPanFeedforwardEnabled() ? "ON" : "OFF");
  Shell_PrintFloat(VisualServo_GetPanFeedforwardGain());
  Shell_Printf(" | gyro=");
  Shell_PrintFloat(VisualServo_GetPanBaseGyroDps());
  Shell_Printf(" ff=");
  Shell_PrintFloat(VisualServo_GetPanFeedforwardDps());
  Shell_Printf(" out=");
  Shell_PrintFloat(VisualServo_GetPanOutputDps());
  Shell_Printf(" dps | imu_age=%lu ms\r\n", VisualServo_GetPanImuAgeMs());
}

static void PrintVsAdaptStatus(void) {
  Shell_Printf("VS adapt: %s | code=%u\r\n",
               VisualServo_GetRangeAdaptEnabled() ? "ON" : "OFF",
               VisualServo_GetRangeScaleCode());
  Shell_Printf("  scale raw=");
  Shell_PrintFloat(VisualServo_GetRangeRawScale());
  Shell_Printf(" filtered=");
  Shell_PrintFloat(VisualServo_GetRangeFilteredScale());
  Shell_Printf(" ref=");
  Shell_PrintFloat(VisualServo_GetRangeReference());
  Shell_Printf("\r\n  gain=");
  Shell_PrintFloat(VisualServo_GetRangeGain());
  Shell_Printf(" limits=[");
  Shell_PrintFloat(VisualServo_GetRangeFarGain());
  Shell_Printf(", ");
  Shell_PrintFloat(VisualServo_GetRangeNearGain());
  Shell_Printf("] alpha=");
  Shell_PrintFloat(VisualServo_GetRangeFilterAlpha());
  Shell_Printf(" err_full=");
  Shell_PrintFloat(VisualServo_GetRangeDynamicErrFull());
  Shell_Printf(" px\r\n");
}

static void Cmd_VsAdapt(void) {
  char *arg1 = strtok(NULL, " ");
  if (arg1 == NULL) {
    PrintVsAdaptStatus();
    return;
  }
  StrToUpper(arg1);

  if (strcmp(arg1, "ON") == 0) {
    VisualServo_SetRangeAdaptEnabled(1);
  } else if (strcmp(arg1, "OFF") == 0) {
    VisualServo_SetRangeAdaptEnabled(0);
  } else if (strcmp(arg1, "CAL") == 0) {
    if (!VisualServo_CalibrateRangeReference()) {
      Shell_Printf("VSADAPT CAL failed: no valid A4 scale\r\n");
      return;
    }
  } else if (strcmp(arg1, "REF") == 0) {
    char *arg2 = strtok(NULL, " ");
    if (arg2 == NULL ||
        !VisualServo_SetRangeReference(MyAtof(arg2))) {
      Shell_Printf("Usage: VSADAPT REF <0.04..0.65>\r\n");
      return;
    }
  } else if (strcmp(arg1, "LIMIT") == 0) {
    char *arg2 = strtok(NULL, " ");
    char *arg3 = strtok(NULL, " ");
    if (arg2 == NULL || arg3 == NULL ||
        !VisualServo_SetRangeGainLimits(MyAtof(arg2), MyAtof(arg3))) {
      Shell_Printf("Usage: VSADAPT LIMIT <far 0.25..2.0> <near 0.25..2.0>\r\n");
      return;
    }
  } else if (strcmp(arg1, "ALPHA") == 0) {
    char *arg2 = strtok(NULL, " ");
    if (arg2 == NULL ||
        !VisualServo_SetRangeFilterAlpha(MyAtof(arg2))) {
      Shell_Printf("Usage: VSADAPT ALPHA <0.01..1.0>\r\n");
      return;
    }
  } else if (strcmp(arg1, "RESET") == 0) {
    VisualServo_ResetRangeAdaptDefaults();
  } else if (strcmp(arg1, "STATUS") != 0) {
    Shell_Printf("Usage: VSADAPT [ON|OFF|CAL|STATUS|REF <scale>|LIMIT <far> <near>|ALPHA <value>|RESET]\r\n");
    return;
  }

  PrintVsAdaptStatus();
}

/* 优化2: 表驱动命令处理 */
/**
 * @brief  解析并执行命令
 * @param  cmd: 命令字符串
 * @note   不区分大小写，基于查找表调用对应Handler
 */
static void Shell_ProcessCommand(char *cmd) {
  // 1. 转换为大写
  StrToUpper(cmd);

  // 2. 提取命令名
  char *token = strtok(cmd, " ");
  if (token == NULL)
    return;

  // 3. 表驱动查找
  for (int i = 0; cmdTable[i].name != NULL; i++) {
    if (strcmp(token, cmdTable[i].name) == 0) {
      cmdTable[i].handler();
      return;
    }
  }

  // 未找到命令
  Shell_Printf("Unknown command: '%s'\r\n", token);
}

/**
 * @brief  简易字符串转浮点数
 * @param  s: 字符串指针
 * @return 转换后的浮点数
 */
static float MyAtof(const char *s) {
  float val = 0.0f;
  int sign = 1;
  if (*s == '-') {
    sign = -1;
    s++;
  }
  // 整数部分
  while (*s >= '0' && *s <= '9') {
    val = val * 10.0f + (*s - '0');
    s++;
  }
  // 小数部分
  if (*s == '.') {
    s++;
    float frac = 0.1f;
    while (*s >= '0' && *s <= '9') {
      val += (*s - '0') * frac;
      frac *= 0.1f;
      s++;
    }
  }
  return val * sign;
}

/**
 * @brief  字符串转大写
 * @param  str: 目标字符串
 */
static void StrToUpper(char *str) {
  while (*str) {
    *str = toupper((unsigned char)*str);
    str++;
  }
}
