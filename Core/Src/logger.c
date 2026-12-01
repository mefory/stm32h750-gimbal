/****
	***********************************************************************************************************************************************************************************
	*	@file  	logger.c
	*	@version V1.0
	*  @date    2023-xx-xx
	*	@author  
	*	@brief   基于W25Q64的简易日志系统
   ************************************************************************************************************************************************************************************
   *  @description
	*
	*	提供简单的日志记录功能，将日志保存在Flash最后1MB区域
	*
>>>>> 文件说明：
	*
	*  1.日志存储在W25Q64的最后1MB空间 (0x700000 - 0x7FFFFF)
	*	2.支持格式化输出
	*	3.简单的线性写入，支持掉电保存
	*
	*******************************************************************************************************************************************************************************************
***/

#include "logger.h"
#include "w25q64.h"
#include "shell.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

#define LOG_START_ADDR  0x700000        // Last 1MB (8MB Total: 0-0x7FFFFF)
#define LOG_MAX_SIZE    0x100000

static uint32_t g_LogHeadAddr = LOG_START_ADDR;
static uint8_t g_LogBuffer[512]; // Temp buffer for formatting

/*************************************************************************************************
*	函 数 名: Logger_Init
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 日志模块初始化
*	说    明: 初始化QSPI Flash，扫描现有日志头	
*************************************************************************************************/

void Logger_Init(void)
{
    // Initialize QSPI
    if (BSP_W25Q_Init() != W25Qxx_OK) {
        Shell_Printf("\r\nLogger: QSPI Init Failed\r\n");
        return;
    }

    // Find Head
    uint32_t addr = LOG_START_ADDR;
    uint32_t end = LOG_START_ADDR + LOG_MAX_SIZE;
    uint16_t len;

    Shell_Printf("\r\nLogger: Scanning...\r\n");
    
    // 我们假设日志是按顺序写入的。
    // 我们在长度字段中查找第一个 0xFFFF 0xFFFF。
    // 为了加快速度，我们可以跳跃，但线性扫描更安全地找到 TAIL。
    // 由于我们处于间接模式，读取速度足够快吗？ 
    // 以 50MB/s 的速度读取 1MB（如果是 DMA）-> 20ms。间接模式一次 1 个字节速度很慢。
    // 优化：检查每个4KB扇区的第一个字节？
    // 不，现在让我们保持简单。如果速度较慢，1MB 扫描可能需要一秒钟。
    // 让我们实现更智能的扫描：
    // 检查扇区 (4KB)。如果扇区以 FFFF 开头，则磁头可能位于前一个扇区（或者这个扇区是空开头）。
    // 如果扇区以数据开头，则磁头位于该扇区或更晚的扇区。
    
    // 快速扇区扫描
    int sector;
    for (sector = 0; sector < (LOG_MAX_SIZE / 4096); sector++) {
        uint32_t sectorAddr = LOG_START_ADDR + sector * 4096;
        uint16_t check;
        BSP_W25Q_Read((uint8_t*)&check, sectorAddr, 2);
        if (check == 0xFFFF) {
            break; 
        }
    }
    
    // 磁头很可能在 'sector'（如果它不是满的并且后面跟着空的）
    // 实际上，如果扇区 N 是空的（FFFF），磁头可能在扇区 N（偏移量为 0）或扇区 N-1。
    // 但是，如果扇区 N 以 FFFF 开头，这意味着没有日志开始于扇区边界。
    // 它不意味着该扇区是完全空的（前一个日志可能溢入其中）。
    // 但是，我们的写入逻辑：当我们写入时，我们可以跨越边界。
    // 如果日志溢入扇区 N，扇区 N 的起始字节将不是 FFFF（它们是数据）。
    
    // 所以：找到第一个以 FFFF 开头的扇区。磁头位于该地址，或者该扇区确实是空的并且磁头位于前一个扇区？ 
    // 实际上，如果日志溢出，扇区开始处的字节就是DATA。它们不太可能是 FFFF（尽管有可能）。
    // 假设 FFFF 意味着如果二进制数据为空，则有风险。但我们写文字。文本永远不是 FFFF。

    
    // 因此，“扇区”是第一个“看起来”为空的扇区，由其前 2 个字节指定。
    // 我们从之前的扇区开始精细扫描（以处理溢出或只是安全）。

    
    uint32_t scanStart = LOG_START_ADDR;
    if (sector > 0) {
        scanStart = LOG_START_ADDR + (sector - 1) * 4096;
    }
    
    addr = scanStart;
    
    // 从那里线性扫描
    while (addr < end)
    {
        BSP_W25Q_Read((uint8_t*)&len, addr, 2);
        if (len == 0xFFFF) {
            break; // 找到空位
        }
        if (len == 0 || len > 2048) { 
            // 可疑长度，可能损坏或结束。
            // 让我们假设结束。
            break;
        }
        addr += 2 + len;
    }
    
    g_LogHeadAddr = addr;
    Shell_Printf("Logger: Head at 0x%X\r\n", g_LogHeadAddr);
}

/*************************************************************************************************
*	函 数 名: Logger_Print
*	入口参数: fmt - 格式化字符串, ... - 可变参数
*	返 回 值: 无
*	函数功能: 记录日志
*	说    明: 将格式化后的日志写入Flash	
*************************************************************************************************/

void Logger_Print(const char* fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf((char*)g_LogBuffer, sizeof(g_LogBuffer), fmt, args);
    va_end(args);

    if (len <= 0) return;
    
    // 检查空间
    if (g_LogHeadAddr + 2 + len >= LOG_START_ADDR + LOG_MAX_SIZE) {
        // 满了
        static int warned = 0;
        if (!warned) {
             Shell_Printf("Logger: Flash Full!\r\n");
             warned = 1;
        }
        return;
    }

    uint16_t payloadLen = (uint16_t)len;
    
    // 写入长度
    BSP_W25Q_Write((uint8_t*)&payloadLen, g_LogHeadAddr, 2);
    
    // 写入数据
    BSP_W25Q_Write(g_LogBuffer, g_LogHeadAddr + 2, len);
    
    g_LogHeadAddr += (2 + len);
}

/*************************************************************************************************
*	函 数 名: Logger_Clear
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 清除日志
*	说    明: 擦除日志存储区域	
*************************************************************************************************/

void Logger_Clear(void)
{
    Shell_Printf("Logger: Erasing 1MB...\r\n");
    // Erase 1MB area. Using 64KB blocks.
    for (int i = 0; i < 16; i++) {
        BSP_W25Q_Erase_Block(LOG_START_ADDR + i * 0x10000);
        Shell_Printf(".");
    }
    g_LogHeadAddr = LOG_START_ADDR;
    Shell_Printf("\r\nLogger: Cleared.\r\n");
}

/*************************************************************************************************
*	函 数 名: Logger_Dump
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 打印所有日志
*	说    明: 从Flash读取并打印所有存储的日志	
*************************************************************************************************/

void Logger_Dump(void)
{
    uint32_t addr = LOG_START_ADDR;
    uint16_t len;
    uint8_t buf[65]; // +1 表示空终止符安全

    
    Shell_Printf("\r\n--- LOG DUMP START ---\r\n");
    while (addr < g_LogHeadAddr)
    {
        // 读取长度
        BSP_W25Q_Read((uint8_t*)&len, addr, 2);
        if (len == 0xFFFF || len == 0) break;
        
        addr += 2;
        
        // 以块为单位读取数据
        uint32_t remaining = len;
        while (remaining > 0) {
            uint32_t chunk = (remaining > 64) ? 64 : remaining;
            BSP_W25Q_Read(buf, addr, chunk);
            
            buf[chunk] = 0; // 空终止
            Shell_Printf("%s", buf); // 打印字符串块
            
            addr += chunk;
            remaining -= chunk;
        }
    }
    Shell_Printf("\r\n--- LOG DUMP END ---\r\n");
}
