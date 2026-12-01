/**
 * @file    trace_logger.h
 * @brief   结构化轨迹记录模块 (高速视觉伺服 trace)
 * @details
 *   针对视觉追踪诊断设计的二进制环形 trace 系统:
 *   - 采集层在 VisualServo_Update (100Hz) 中填 RAM 页缓冲 (零阻塞)
 *   - 主循环检测页满后批量刷入 W25Q64 Flash (1-2ms, 不挤占控制环)
 *   - TRACE DUMP 以二进制流经 UART1 输出, PC 端脚本解析
 *
 *   存储布局 (W25Q64 8MB):
 *     0x000000 - 0x5FFFFF  空闲 (6MB)
 *     0x600000 - 0x6FFFFF  Trace 区 (1MB)   <-- 本模块
 *     0x700000 - 0x7FFFFF  文本日志 (1MB, logger.c)
 *
 *   容量: (1MB-4KB) / 32B = 32640 条 @ 100Hz ≈ 5.4 分钟
 */

#ifndef __TRACE_LOGGER_H
#define __TRACE_LOGGER_H

#include "main.h"
#include <stdint.h>

/* ==================== 存储布局 ==================== */
#define TRACE_START_ADDR  0x600000UL  /* Trace 区起始 (1MB) */
#define TRACE_MAX_SIZE    0x100000UL  /* 1MB */
#define TRACE_END_ADDR    (TRACE_START_ADDR + TRACE_MAX_SIZE)

/* ==================== 上电自动记录 ==================== */
/* 设为 0 禁用上电自动录制, 改为通过 TRACE START / TRACE AUTO 命令手动触发.
 * 注意: Trace_Init 仍会读 Flash header 恢复 s_RecordCount (保留上次数据),
 *       只是上电后不再自动进入 RUNNING 状态. */
#define TRACE_AUTO_ENABLE       0U
#define TRACE_AUTO_SAMPLE_RATE  100U
#define TRACE_AUTO_DURATION_MS  60000UL
#define TRACE_RAM_RECORD_MAX \
  ((TRACE_AUTO_SAMPLE_RATE * TRACE_AUTO_DURATION_MS) / 1000U)

/* ==================== 记录格式 ====================
 * 定长 32 字节, 256(Flash页大小) / 32 = 8 条/页, 写入最高效
 * 字段顺序按自然对齐, pad 保证总长 32
 * 结构体 magic (0x54524143 = 'TRAC') 用于 PC 端校验起始
 */
#pragma pack(push, 1)
typedef struct {
  uint32_t tick;         /* 4B  采样时刻 HAL_GetTick (ms) */
  uint32_t frame_tick;   /* 4B  最后视觉帧时间戳 (算延迟/帧间隔) */
  uint16_t vision_x;     /* 2B  目标像素 X */
  uint16_t vision_y;     /* 2B  目标像素 Y */
  int16_t  err_x;        /* 2B  像素误差 X (相对中心 320) */
  int16_t  err_y;        /* 2B  像素误差 Y (相对中心 240) */
  uint16_t pan_delay;    /* 2B  Pan 速度 (延时μs, 0=停止) */
  uint16_t tilt_delay;   /* 2B  Tilt 速度 (延时μs) */
  uint8_t  pan_dir;      /* 1B  Pan 方向 */
  uint8_t  tilt_dir;     /* 1B  Tilt 方向 */
  uint8_t  flags;        /* 1B  bit0:lost bit1:vel_pan bit2:vel_tilt bit3:search */
  uint8_t  aim_mode;     /* 1B  SEARCH/CENTER/CIRCLE6 */
  uint8_t  track_mode;   /* 1B  IDLE/TARGET/CIRCLE */
  uint8_t  vision_seq;   /* 1B  Maix 0xAA 包序号/航点低8位 */
  uint8_t  vision_flags; /* 1B  Maix 0xAA flags 原值 */
  uint8_t  pad[5];       /* 5B  [0]=OLED在线, [1..4]=OLED错误计数 */
} TraceRecord_t;         /* = 32 字节 */
#pragma pack(pop)

/* 编译期断言: 记录必须是 32 字节 (保证页对齐) */
typedef char trace_record_size_check[sizeof(TraceRecord_t) == 32 ? 1 : -1];

/* ==================== 文件头 ==================== */
#define TRACE_MAGIC    0x54524143UL   /* 'TRAC' 小端 = 0x43,0x41,0x52,0x54 */
#define TRACE_VER      2U

#pragma pack(push, 1)
typedef struct {
  uint32_t magic;        /* TRACE_MAGIC */
  uint16_t version;      /* 格式版本 */
  uint16_t record_size;  /* 32 */
  uint32_t sample_rate;  /* 采样率 Hz (100 或 50) */
  uint32_t record_count; /* 有效记录数 (STOP 时固化) */
  uint32_t start_tick;   /* 起始 tick */
  uint32_t reserved;     /* 预留 */
} TraceHeader_t;         /* = 24 字节 */
#pragma pack(pop)

/* ==================== 接口 ==================== */

/**
 * @brief  初始化 trace 模块
 * @note   读 Flash 头, 恢复 record_count. 不擦除. 主循环前调用.
 */
void Trace_Init(void);

/**
 * @brief  开始记录
 * @param  sample_rate_hz: 100 或 50
 * @note   擦除 trace 区并写文件头. 采集从下一帧开始.
 */
void Trace_Start(uint32_t sample_rate_hz);

/**
 * @brief  开始限时记录
 * @param  sample_rate_hz: 100 或 50
 * @param  duration_ms: 自动停止时间, 0 使用默认 60s
 */
void Trace_StartAuto(uint32_t sample_rate_hz, uint32_t duration_ms);

/**
 * @brief  停止记录
 * @note   刷残余缓冲, 回写最终 record_count 到文件头
 */
void Trace_Stop(void);

/**
 * @brief  采集一条记录 (在 100Hz 控制环中调用, 零阻塞)
 * @param  sample_now: 1=本周期采样 (调用方按采样率分频后传入)
 * @details 仅 memcpy 到 RAM 页缓冲, 不碰 Flash
 */
void Trace_Sample(uint8_t sample_now);

/**
 * @brief  主循环刷写检查 (每轮调用)
 * @note   页满时写一页 Flash, 在控制环 tick 判定之外执行
 */
void Trace_Flush(void);

/**
 * @brief  Trace 后台服务
 * @note   主循环调用, 用于自动记录到时停止并固化文件头
 */
void Trace_Service(void);

/**
 * @brief  以二进制流 dump 全部记录到 UART1
 * @note   格式: [帧头 SYNC][TraceHeader][records...][CRC]
 *         阻塞式发送, 数据量大时耗时较长
 */
void Trace_Dump(void);

/**
 * @brief  擦除 trace 区
 */
void Trace_Clear(void);

/**
 * @brief  打印状态信息
 */
void Trace_Status(void);

/**
 * @brief  查询是否正在记录
 * @retval 1=记录中 0=停止
 */
uint8_t Trace_IsRunning(void);

/* ==================== 状态查询 (OLED/按键用) ==================== */
/* 数值与内部 TraceState_t 一致, 重命名为对外可见类型 */
typedef enum {
  TRACE_STATE_IDLE = 0,
  TRACE_STATE_RUNNING,
  TRACE_STATE_WRITING,
  TRACE_STATE_FULL,
} TraceStateName_t;

/**
 * @brief  查询当前 trace 状态
 * @retval TRACE_STATE_IDLE / RUNNING / WRITING / FULL
 */
TraceStateName_t Trace_GetState(void);

/**
 * @brief  查询 RUNNING 剩余时间
 * @retval 剩余毫秒; 非 RUNNING 或非自动模式返回 0
 */
uint32_t Trace_GetRemainMs(void);

/**
 * @brief  查询 WRITING 已写入条数 (刷盘进度)
 * @retval s_SaveIndex (0 ~ s_RecordCount)
 */
uint32_t Trace_GetSaveProgress(void);

/**
 * @brief  查询已采集/已存储总条数
 * @retval RUNNING 时为已采条数; WRITING 时为待写总数; IDLE 时为已存条数
 */
uint32_t Trace_GetRecordCount(void);

/**
 * @brief Enable or disable low-overhead live binary telemetry on USART1.
 * @param sample_rate_hz 0=off, otherwise 50 or 100.
 * @note Frame: [A6 6A A6 6A][seq u16][TraceRecord_t 32B][CRC16 u16].
 *       ESP may control this stream through the UART4 0xD0 sideband frame.
 */
void Trace_LiveSetRate(uint32_t sample_rate_hz);

/** @brief Print live telemetry rate and drop count. */
void Trace_LiveStatus(void);

#endif /* __TRACE_LOGGER_H */
