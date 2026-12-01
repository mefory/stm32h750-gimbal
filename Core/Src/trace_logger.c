/**
 * @file    trace_logger.c
 * @brief   结构化轨迹记录模块实现
 * @details
 *   核心设计: 采集与存储解耦, 保证 100Hz 控制环零阻塞.
 *
 *   采集 (VisualServo_Update, 100Hz):
 *     1. memcpy 一条 32B 记录到 RAM 采集页
 *     2. 采集页满 (256B = 8条) → 置 pageReady 标志, 切换到另一页
 *     3. 全程只动 RAM, 不碰 Flash
 *
 *   刷写 (Trace_Flush, 主循环控制环外):
 *     1. 检测 pageReady 标志
 *     2. BSP_W25Q_Write 写一页 (256B) 到 Flash
 *     3. 清标志, 递进 Flash 地址
 *     4. Flash 写满 → 自动 STOP
 *
 *   采样率分频: sample_rate=100 时不分频, =50 时调用方隔帧传 sample_now=1
 */

#include "trace_logger.h"
#include "w25q64.h"
#include "shell.h"
#include "gimbal.h"
#include "oled.h"
#include "visual_servo.h"
#include <string.h>

/* 外部变量 ------------------------------------------------------------*/
extern UART_HandleTypeDef huart1;  /* USART1, dump 输出 */

/* ==================== 私有常量 ==================== */
#define TRACE_PAGE_SIZE       256U            /* W25Q64 页大小 */
#define TRACE_RECORDS_PER_PAGE (TRACE_PAGE_SIZE / sizeof(TraceRecord_t))  /* 8 */

/* 文件头独占首扇区, 防止 STOP 回写 header 时擦掉数据 */
#define TRACE_HEADER_SIZE 0x1000U
#define TRACE_DATA_ADDR  (TRACE_START_ADDR + TRACE_HEADER_SIZE)
#define TRACE_DATA_MAX   (TRACE_MAX_SIZE - TRACE_HEADER_SIZE)

/* dump 同步帧头 (PC 端按此对齐) */
static const uint8_t TRACE_DUMP_SYNC[8] = {
    0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A
};

static const uint8_t TRACE_LIVE_SYNC[4] = {0xA6, 0x6A, 0xA6, 0x6A};

#pragma pack(push, 1)
typedef struct {
  uint8_t sync[4];
  uint16_t seq;
  TraceRecord_t record;
  uint16_t crc16;
} TraceLiveFrame_t;
#pragma pack(pop)

typedef char trace_live_frame_size_check[
    sizeof(TraceLiveFrame_t) == 40 ? 1 : -1];

/* ==================== 模块状态 ==================== */
typedef enum {
  TRACE_IDLE = 0,
  TRACE_RUNNING,
  TRACE_WRITING,
  TRACE_FULL
} TraceState_t;

static volatile TraceState_t s_State = TRACE_IDLE;

/* 1分钟 trace 全量 SRAM 缓冲: 6000 * 32B = 192KB, 放 D2 SRAM */
static TraceRecord_t s_RamRecords[TRACE_RAM_RECORD_MAX]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t s_SavePage[TRACE_PAGE_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/* Flash 写入游标 */
static uint32_t s_FlashDataAddr = TRACE_DATA_ADDR;  /* 下一条记录写入地址 */
static volatile uint32_t s_RecordCount = 0;         /* 已记录条数 */
static uint32_t s_SaveIndex = 0;                    /* 已写入 Flash 的记录数 */

/* 配置 */
static uint32_t s_SampleRate = 100;  /* Hz */
static uint32_t s_StartTick = 0;
static uint8_t s_AutoActive = 0;
static uint32_t s_AutoDurationMs = 0;
static uint32_t s_LiveRate = 0;
static uint8_t s_LiveDivider = 0;
static uint16_t s_LiveSeq = 0;
static uint32_t s_LiveDrops = 0;

/* ==================== 私有函数声明 ==================== */
static void Trace_WriteHeader(void);
static void Trace_EraseArea(void);
static void Trace_ResetRamBuffer(void);
static void Trace_SaveStep(void);
static uint32_t Trace_DataAddrFromCount(uint32_t count);
static void Trace_FillRecord(TraceRecord_t *rec);
static uint16_t Trace_Crc16(const uint8_t *data, uint32_t len);
static void Trace_SendLive(const TraceRecord_t *rec);

/* ==================== 接口实现 ==================== */

void Trace_Init(void) {
  /* QSPI 已由 Logger_Init 初始化, 这里只读文件头恢复状态 */
  TraceHeader_t hdr;
  memset(&hdr, 0xFF, sizeof(hdr));
  BSP_W25Q_Read((uint8_t *)&hdr, TRACE_START_ADDR, sizeof(hdr));

  uint32_t max_records = TRACE_DATA_MAX / sizeof(TraceRecord_t);
  if (hdr.magic == TRACE_MAGIC && hdr.record_size == sizeof(TraceRecord_t) &&
      hdr.record_count <= max_records) {
    s_SampleRate = (hdr.sample_rate > 0) ? hdr.sample_rate : 100;
    s_RecordCount = hdr.record_count;
    s_StartTick = hdr.start_tick;
    s_FlashDataAddr = Trace_DataAddrFromCount(s_RecordCount);
    Shell_Printf("Trace: loaded header (rate=%lu, count=%lu)\r\n",
                 (unsigned long)s_SampleRate, (unsigned long)s_RecordCount);
  } else {
    s_SampleRate = 100;
    s_RecordCount = 0;
    s_StartTick = 0;
    s_FlashDataAddr = TRACE_DATA_ADDR;
    Shell_Printf("Trace: no valid header (empty)\r\n");
  }
  s_State = TRACE_IDLE;
  Trace_ResetRamBuffer();
  if (s_RecordCount > 0)
    s_SaveIndex = s_RecordCount;

#if TRACE_AUTO_ENABLE
  if (s_RecordCount > 0) {
    Shell_Printf("Trace: saved trace kept, use TRACE DUMP or TRACE CLEAR.\r\n");
  } else {
    Shell_Printf("Trace: auto capture %lus @ %luHz\r\n",
                 (unsigned long)(TRACE_AUTO_DURATION_MS / 1000UL),
                 (unsigned long)TRACE_AUTO_SAMPLE_RATE);
    Trace_StartAuto(TRACE_AUTO_SAMPLE_RATE, TRACE_AUTO_DURATION_MS);
  }
#endif
}

void Trace_Start(uint32_t sample_rate_hz) {
  s_AutoActive = 0;
  s_AutoDurationMs = 0;
  if (sample_rate_hz != 100 && sample_rate_hz != 50) {
    sample_rate_hz = 100;
  }
  s_SampleRate = sample_rate_hz;

  /* Erasing 1MB is blocking. Stop any stale velocity command first so the
   * stepper ISR cannot keep moving the gimbal while the main loop is paused. */
  VisualServo_Reset();
  g_VisionLost = 1;
  g_TrackMode = TRACK_MODE_IDLE;

  /* 1. 擦除整个 trace 区 */
  Shell_Printf("Trace: erasing 1MB...\r\n");
  Trace_EraseArea();
  Shell_Printf("Trace: erased.\r\n");

  /* 2. 重置状态 */
  s_RecordCount = 0;
  s_StartTick = HAL_GetTick();
  s_FlashDataAddr = TRACE_DATA_ADDR;
  Trace_ResetRamBuffer();

  /* 3. 写文件头 */
  Trace_WriteHeader();

  s_State = TRACE_RUNNING;
  Shell_Printf("Trace: START (rate=%luHz, %lu records max)\r\n",
               (unsigned long)s_SampleRate,
               (unsigned long)TRACE_RAM_RECORD_MAX);
}

void Trace_StartAuto(uint32_t sample_rate_hz, uint32_t duration_ms) {
  Trace_Start(sample_rate_hz);
  s_AutoDurationMs = (duration_ms > 0) ? duration_ms : TRACE_AUTO_DURATION_MS;
  s_AutoActive = 1;
}

void Trace_Stop(void) {
  if (s_State != TRACE_RUNNING)
    return;
  s_AutoActive = 0;
  s_State = TRACE_WRITING;
  s_SaveIndex = 0;
  s_FlashDataAddr = TRACE_DATA_ADDR;
  Shell_Printf("Trace: STOP (%lu records), saving to Flash...\r\n",
               (unsigned long)s_RecordCount);
  if (s_RecordCount == 0) {
    Trace_WriteHeader();
    s_State = TRACE_IDLE;
  }
}

void Trace_Sample(uint8_t sample_now) {
  if (!sample_now)
    return;

  uint8_t store_now = (s_State == TRACE_RUNNING) ? 1U : 0U;
  static uint8_t s_StoreDivider = 0;
  if (store_now && s_SampleRate == 50U) {
    s_StoreDivider ^= 1U;
    store_now = (s_StoreDivider == 0U) ? 1U : 0U;
  }

  uint8_t live_now = (s_LiveRate > 0U) ? 1U : 0U;
  if (live_now && s_LiveRate == 50U) {
    s_LiveDivider ^= 1U;
    live_now = (s_LiveDivider == 0U) ? 1U : 0U;
  }
  if (!store_now && !live_now) {
    return;
  }

  TraceRecord_t rec;
  Trace_FillRecord(&rec);

  if (store_now && s_RecordCount < TRACE_RAM_RECORD_MAX) {
    s_RamRecords[s_RecordCount++] = rec;
  }
  if (live_now) {
    Trace_SendLive(&rec);
  }
}

void Trace_Flush(void) {
  if (s_State == TRACE_WRITING)
    Trace_SaveStep();
}

void Trace_Service(void) {
  if (s_State == TRACE_RUNNING && s_RecordCount >= TRACE_RAM_RECORD_MAX) {
    Shell_Printf("Trace: RAM buffer full, stopping...\r\n");
    Trace_Stop();
    return;
  }
  if (!s_AutoActive)
    return;
  if (s_State != TRACE_RUNNING) {
    s_AutoActive = 0;
    return;
  }
  if ((HAL_GetTick() - s_StartTick) >= s_AutoDurationMs ||
      s_RecordCount >= TRACE_RAM_RECORD_MAX) {
    Shell_Printf("Trace: AUTO duration reached, stopping...\r\n");
    Trace_Stop();
  }
}

void Trace_Dump(void) {
  if (s_State == TRACE_WRITING) {
    Shell_Printf("Trace: saving to Flash, please wait...\r\n");
    return;
  }

  uint32_t live_rate = s_LiveRate;
  s_LiveRate = 0;

  /* The 115200-baud binary dump takes several seconds and blocks the main
   * loop. Stop the gimbal before transmitting instead of holding old speed. */
  VisualServo_Reset();
  g_VisionLost = 1;
  g_TrackMode = TRACK_MODE_IDLE;

  /* 等待 UART1 空闲 (可能上一个 Shell_Printf 的 DMA 还在发) */
  uint32_t timeout = HAL_GetTick();
  while (huart1.gState != HAL_UART_STATE_READY) {
    if (HAL_GetTick() - timeout > 200) break;
  }

  /* 读文件头 */
  TraceHeader_t hdr;
  memset(&hdr, 0xFF, sizeof(hdr));
  BSP_W25Q_Read((uint8_t *)&hdr, TRACE_START_ADDR, sizeof(hdr));
  uint32_t count = (hdr.magic == TRACE_MAGIC) ? hdr.record_count : 0;

  Shell_Printf("\r\n=== TRACE DUMP START === (%lu records)\r\n",
               (unsigned long)count);
  Shell_Printf("Send sync + binary now, switch receiver to RAW mode.\r\n");

  /* 等 Shell_Printf 的文本输出通过 DMA 发完 */
  timeout = HAL_GetTick();
  while (huart1.gState != HAL_UART_STATE_READY) {
    if (HAL_GetTick() - timeout > 300) break;
  }
  HAL_Delay(50);  /* 确保终端文本显示完毕, 提示用户切换 */

  /* ---- 二进制流: [SYNC 8B][HEADER 24B][records N×32B] ---- */
  HAL_UART_Transmit(&huart1, (uint8_t *)TRACE_DUMP_SYNC, 8, 1000);
  HAL_UART_Transmit(&huart1, (uint8_t *)&hdr, sizeof(hdr), 1000);

  /* 分页读 Flash 并发送 */
  uint32_t sent_records = 0;
  uint8_t page_buf[TRACE_PAGE_SIZE];

  while (sent_records < count) {
    uint32_t addr = TRACE_DATA_ADDR + sent_records * sizeof(TraceRecord_t);
    uint32_t chunk_records = count - sent_records;
    if (chunk_records > TRACE_RECORDS_PER_PAGE)
      chunk_records = TRACE_RECORDS_PER_PAGE;
    uint32_t chunk_bytes = chunk_records * sizeof(TraceRecord_t);

    BSP_W25Q_Read(page_buf, addr, chunk_bytes);
    HAL_UART_Transmit(&huart1, page_buf, chunk_bytes, 2000);

    sent_records += chunk_records;
  }

  /* CRC32 尾 (简单累加和, 方便 PC 端校验) */
  uint32_t crc = 0;
  /* CRC 这里用 record_count 作为简单完整性标记 */
  crc = count ^ 0xDEADBEEF;
  HAL_UART_Transmit(&huart1, (uint8_t *)&crc, 4, 1000);

  HAL_Delay(20);
  Shell_Printf("\r\n=== TRACE DUMP END ===\r\n");
  s_LiveRate = live_rate;
}

void Trace_Clear(void) {
  Trace_EraseArea();
  s_State = TRACE_IDLE;
  s_RecordCount = 0;
  s_AutoActive = 0;
  s_AutoDurationMs = 0;
  Trace_ResetRamBuffer();
  s_FlashDataAddr = TRACE_DATA_ADDR;
  Shell_Printf("Trace: cleared.\r\n");
}

void Trace_Status(void) {
  const char *state_name = "IDLE";
  if (s_State == TRACE_RUNNING) state_name = "RUNNING";
  else if (s_State == TRACE_WRITING) state_name = "WRITING";
  else if (s_State == TRACE_FULL) state_name = "FULL";

  uint32_t max_records = TRACE_RAM_RECORD_MAX;
  uint32_t used_kb = (s_FlashDataAddr - TRACE_START_ADDR) / 1024;

  Shell_Printf("=== Trace Status ===\r\n");
  Shell_Printf("  State:    %s\r\n", state_name);
  Shell_Printf("  Rate:     %lu Hz\r\n", (unsigned long)s_SampleRate);
  Shell_Printf("  Records:  %lu / %lu\r\n",
               (unsigned long)s_RecordCount, (unsigned long)max_records);
  Shell_Printf("  Flash:    %lu KB / %lu KB\r\n",
               (unsigned long)used_kb, (unsigned long)(TRACE_MAX_SIZE / 1024));
  Shell_Printf("  Save:     %lu / %lu records\r\n",
               (unsigned long)s_SaveIndex, (unsigned long)s_RecordCount);
  if (s_State == TRACE_RUNNING) {
    uint32_t elapsed = (HAL_GetTick() - s_StartTick) / 1000;
    Shell_Printf("  Elapsed:  %lu s\r\n", (unsigned long)elapsed);
    if (s_AutoActive) {
      uint32_t elapsed_ms = HAL_GetTick() - s_StartTick;
      uint32_t remain_ms =
          (elapsed_ms >= s_AutoDurationMs) ? 0 : (s_AutoDurationMs - elapsed_ms);
      Shell_Printf("  Auto:     ON, remain=%lu s\r\n",
                   (unsigned long)((remain_ms + 999UL) / 1000UL));
    }
  } else if (s_State == TRACE_WRITING) {
    Shell_Printf("  Saved:    writing, wait before TRACE DUMP\r\n");
  } else if (s_RecordCount > 0) {
    Shell_Printf("  Saved:    yes, TRACE DUMP to read\r\n");
  }
}

uint8_t Trace_IsRunning(void) {
  return (s_State == TRACE_RUNNING) ? 1 : 0;
}

TraceStateName_t Trace_GetState(void) {
  return (TraceStateName_t)s_State;
}

uint32_t Trace_GetRemainMs(void) {
  if (s_State != TRACE_RUNNING || !s_AutoActive || s_AutoDurationMs == 0U) {
    return 0U;
  }
  uint32_t elapsed = HAL_GetTick() - s_StartTick;
  return (elapsed >= s_AutoDurationMs) ? 0U : (s_AutoDurationMs - elapsed);
}

uint32_t Trace_GetSaveProgress(void) {
  return s_SaveIndex;
}

uint32_t Trace_GetRecordCount(void) {
  return s_RecordCount;
}

void Trace_LiveSetRate(uint32_t sample_rate_hz) {
  if (sample_rate_hz != 0U && sample_rate_hz != 50U &&
      sample_rate_hz != 100U) {
    sample_rate_hz = 50U;
  }
  s_LiveRate = sample_rate_hz;
  s_LiveDivider = 0;
  s_LiveSeq = 0;
  s_LiveDrops = 0;
  Shell_Printf("Trace live: %s", s_LiveRate ? "ON" : "OFF");
  if (s_LiveRate) {
    Shell_Printf(" (%luHz)", (unsigned long)s_LiveRate);
  }
  Shell_Printf("\r\n");
}

void Trace_LiveStatus(void) {
  Shell_Printf("Trace live: rate=%luHz seq=%u drops=%lu\r\n",
               (unsigned long)s_LiveRate, s_LiveSeq,
               (unsigned long)s_LiveDrops);
}

/* ==================== 私有函数 ==================== */

static void Trace_WriteHeader(void) {
  TraceHeader_t hdr;
  hdr.magic = TRACE_MAGIC;
  hdr.version = TRACE_VER;
  hdr.record_size = sizeof(TraceRecord_t);
  hdr.sample_rate = s_SampleRate;
  hdr.record_count = s_RecordCount;
  hdr.start_tick = s_StartTick;
  hdr.reserved = 0xFFFFFFFF;

  /* 文件头在扇区首, 需先擦除该扇区 (页写不能 1→0) */
  BSP_W25Q_Erase_Sector(TRACE_START_ADDR);
  BSP_W25Q_Write((uint8_t *)&hdr, TRACE_START_ADDR, sizeof(hdr));
}

static void Trace_EraseArea(void) {
  /* 1MB = 16 × 64KB 块 */
  for (uint32_t i = 0; i < 16; i++) {
    BSP_W25Q_Erase_Block(TRACE_START_ADDR + i * 0x10000UL);
  }
}

static void Trace_ResetRamBuffer(void) {
  s_SaveIndex = 0;
  memset(s_SavePage, 0xFF, sizeof(s_SavePage));
}

static void Trace_SaveStep(void) {
  if (s_SaveIndex >= s_RecordCount) {
    Trace_WriteHeader();
    s_State = TRACE_IDLE;
    Shell_Printf("Trace: SAVE DONE (%lu records)\r\n",
                 (unsigned long)s_RecordCount);
    return;
  }

  if (s_FlashDataAddr + TRACE_PAGE_SIZE > TRACE_END_ADDR) {
    Trace_WriteHeader();
    s_State = TRACE_FULL;
    Shell_Printf("Trace: Flash FULL while saving (%lu records)\r\n",
                 (unsigned long)s_SaveIndex);
    return;
  }

  uint32_t remain = s_RecordCount - s_SaveIndex;
  uint32_t chunk_records =
      (remain > TRACE_RECORDS_PER_PAGE) ? TRACE_RECORDS_PER_PAGE : remain;
  uint32_t chunk_bytes = chunk_records * sizeof(TraceRecord_t);

  memset(s_SavePage, 0xFF, sizeof(s_SavePage));
  memcpy(s_SavePage, &s_RamRecords[s_SaveIndex], chunk_bytes);
  BSP_W25Q_Write(s_SavePage, s_FlashDataAddr, TRACE_PAGE_SIZE);

  s_SaveIndex += chunk_records;
  s_FlashDataAddr += TRACE_PAGE_SIZE;
}

static uint32_t Trace_DataAddrFromCount(uint32_t count) {
  uint32_t bytes = count * sizeof(TraceRecord_t);
  uint32_t pages = (bytes + TRACE_PAGE_SIZE - 1U) / TRACE_PAGE_SIZE;
  uint32_t addr = TRACE_DATA_ADDR + pages * TRACE_PAGE_SIZE;
  return (addr <= TRACE_END_ADDR) ? addr : TRACE_END_ADDR;
}

static void Trace_FillRecord(TraceRecord_t *rec) {
  rec->tick = HAL_GetTick();
  rec->frame_tick = g_LastFrameTick;
  rec->vision_x = g_VisionX;
  rec->vision_y = g_VisionY;
  rec->err_x = (int16_t)g_VisualServo.ErrPixelX;
  rec->err_y = (int16_t)g_VisualServo.ErrPixelY;
  rec->pan_delay = g_AimSearchActive ? g_AimSearchDelayUs
                                     : (uint16_t)g_VisualServo.CurDelayPan;
  rec->tilt_delay = (uint16_t)g_VisualServo.CurDelayTilt;
  rec->pan_dir = g_AimSearchActive ? g_AimSearchDir
                                   : g_VisualServo.CurDirPan;
  rec->tilt_dir = g_VisualServo.CurDirTilt;
  rec->flags = (g_VisionLost ? 0x01 : 0)
             | (g_VisualServo.VelActivePan ? 0x02 : 0)
             | (g_VisualServo.VelActiveTilt ? 0x04 : 0)
             | (g_AimSearchActive ? 0x08 : 0);
  rec->aim_mode = (uint8_t)g_AimMode;
  rec->track_mode = (uint8_t)g_TrackMode;
  rec->vision_seq = g_VisionSeq;
  rec->vision_flags = g_VisionFlags;
  rec->pad[0] = OLED_IsOnline() ? 1u : 0u;
  uint32_t oledErrors = OLED_GetErrorCount();
  memcpy(&rec->pad[1], &oledErrors, sizeof(oledErrors));
}

static uint16_t Trace_Crc16(const uint8_t *data, uint32_t len) {
  uint16_t crc = 0xFFFFU;
  for (uint32_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                            : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void Trace_SendLive(const TraceRecord_t *rec) {
  TraceLiveFrame_t frame;
  memcpy(frame.sync, TRACE_LIVE_SYNC, sizeof(frame.sync));
  frame.seq = s_LiveSeq++;
  frame.record = *rec;
  frame.crc16 = Trace_Crc16((const uint8_t *)&frame.seq,
                            sizeof(frame.seq) + sizeof(frame.record));
  if (Shell_WriteBinary((const uint8_t *)&frame, sizeof(frame)) !=
      sizeof(frame)) {
    s_LiveDrops++;
  }
}
