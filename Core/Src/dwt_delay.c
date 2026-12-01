/**
 * @file    dwt_delay.c
 * @brief   DWT计数器延时实现
 * @details 使用Cortex-M7的DWT CYCCNT计数器实现高精度延时
 *          - 当前系统核心时钟400MHz时，1个周期=2.5ns
 *          - 64位时间戳自动处理溢出
 */

#include "dwt_delay.h"

/**
 * @brief  初始化DWT计数器
 * @note   使能ITM跟踪模块和CYCCNT周期计数器
 */
void DWT_Init(void)
{
    // 先禁用TRC
    CoreDebug->DEMCR &= ~CoreDebug_DEMCR_TRCENA_Msk;
    // 再使能TRC
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    // 先禁用CYCCNT
    DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
    // 再使能CYCCNT
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    // 清零计数器
    DWT->CYCCNT = 0;
}

/**
 * @brief  微秒级延时（阻塞）
 */
void DWT_Delay_us(volatile uint32_t us)
{
    uint32_t startTick = DWT->CYCCNT;
    uint32_t delayTicks = us * (SystemCoreClock / 1000000);

    while ((DWT->CYCCNT - startTick) < delayTicks);
}

/**
 * @brief  纳秒级延时（阻塞，近似）
 * @note   计算公式: cycles = ns × (SystemCoreClock / 1e9)
 *         为避免浮点运算，使用: ns × (SystemCoreClock / 1e6) / 1000
 */
void DWT_Delay_ns(volatile uint32_t ns)
{
    uint32_t startTick = DWT->CYCCNT;

    // 计算所需周期数
    uint32_t delayTicks = (ns * (SystemCoreClock / 1000000)) / 1000;

    // 确保至少1个周期
    if (ns > 0 && delayTicks == 0) delayTicks = 1;

    while ((DWT->CYCCNT - startTick) < delayTicks);
}

/**
 * @brief  毫秒级延时（阻塞）
 */
void DWT_Delay_ms(volatile uint32_t ms)
{
    while (ms--) {
        DWT_Delay_us(1000);
    }
}

/**
 * @brief  获取64位微秒时间戳
 * @note   使用静态变量跟踪总周期数和上次计数器值
 *         检测32位溢出并正确累加
 */
uint64_t DWT_GetMicros(void)
{
    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();

    static volatile uint32_t last_cyccnt = 0;
    static volatile uint64_t total_cycles = 0;

    uint32_t current_cyccnt = DWT->CYCCNT;

    // 检测溢出：当前值小于上次值说明发生了溢出
    if (current_cyccnt < last_cyccnt) {
        total_cycles += (uint64_t)current_cyccnt + (0xFFFFFFFF - last_cyccnt) + 1;
    } else {
        total_cycles += (current_cyccnt - last_cyccnt);
    }
    last_cyccnt = current_cyccnt;

    // 周期数转微秒数
    uint64_t result = total_cycles / (SystemCoreClock / 1000000);

    // 恢复中断状态
    if (!primask_bit) {
        __enable_irq();
    }

    return result;
}
